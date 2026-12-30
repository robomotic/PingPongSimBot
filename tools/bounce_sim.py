#!/usr/bin/env python3
"""MuJoCo experiment: bounce the ball on the paddle (issue #6, step 5). Simulation only; nothing talks to the robot.

It reuses the arm + paddle + ball scene of throw_sim.py and adds:

* a ball that bounces (contact stiffness and damping set for a chosen restitution);
* a small inverse-kinematics loop that moves the blade up/down and tilts it, with all 7 joints, joint limits kept;
* the "mirror" rule for the stroke: the blade moves down a little while the ball goes up and up while it comes
  down, like a mirror image scaled by `k`. So the blade is always moving up when the ball arrives, and the paddle
  never stops swinging. `k` grows when the ball has too little energy and shrinks when it has too much;
* a tilt at the hit that sends the ball back toward the blade centre.

By default the controller knows the ball's true position and speed. `--fps 30 --delay 0.05` gives it only a
sample every frame, some time late, and it predicts the flight in between (still far better than the real camera,
which loses a ball more than about 1 cm above the blade today).

    python tools/bounce_sim.py                               # numbers only
    python tools/bounce_sim.py --video bounce.mp4            # and a video
    python tools/bounce_sim.py --offset 25 0 --video b.mp4   # ball dropped 25 mm off the centre
    python tools/bounce_sim.py --no-control --video dead.mp4 # paddle held still: the bounces die out
    python tools/bounce_sim.py --from-rest --video launch.mp4  # ball lying on the blade, launched by a stroke

Run with: MUJOCO_GL=glfw (or egl) ~/.pyenv/versions/antifake/bin/python3 tools/bounce_sim.py ...
"""
import argparse
import os
import sys

import numpy as np

import mujoco

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from throw_sim import BALL_R, LEVEL, TORQUE_NM, VMAX_RAD_S, Sim, ticks_to_q  # noqa: E402

G = 9.81


def set_bounce(m, restitution, contact_s=0.004):
    """Make ball/blade contacts springy: a spring-damper whose half period is `contact_s` and which gives back
    `restitution` of the speed on a blade that does not move."""
    zeta = -np.log(restitution) / np.sqrt(np.pi**2 + np.log(restitution) ** 2)
    w = np.pi / (contact_s * np.sqrt(1 - zeta**2))
    for name in ("ball", "blade"):
        g = m.geom(name).id
        m.geom_solref[g] = (-w * w, -2 * zeta * w)
        m.geom_solimp[g] = (0.99, 0.99, 0.001, 0.5, 2)


class BladeIK:
    """Joint targets for a blade-centre position and a blade normal. The blade is a disc, so turning about its own
    normal is left free; staying over the same spot counts less than height and tilt."""

    def __init__(self, sim):
        self.m = sim.m
        self.scratch = mujoco.MjData(sim.m)
        self.qadr, self.vadr = sim.qadr, sim.vadr
        self.sid = sim.m.site("blade_centre").id
        self.lo = np.array([sim.m.jnt_range[sim.m.joint(f"rev_motor_0{i + 1}").id][0] for i in range(7)])
        self.hi = np.array([sim.m.jnt_range[sim.m.joint(f"rev_motor_0{i + 1}").id][1] for i in range(7)])
        self.q = ticks_to_q(sim.m, LEVEL)
        self.home_p, self.home_n = self.pose(self.q)

    def pose(self, q):
        self.scratch.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, self.scratch)
        mujoco.mj_comPos(self.m, self.scratch)
        R = self.scratch.site_xmat[self.sid].reshape(3, 3)
        return self.scratch.site_xpos[self.sid].copy(), R[:, 2].copy()

    def solve(self, p_des, n_des, iters=2):
        for _ in range(iters):
            p, n = self.pose(self.q)
            jp, jr = np.zeros((3, self.m.nv)), np.zeros((3, self.m.nv))
            mujoco.mj_jacSite(self.m, self.scratch, jp, jr, self.sid)
            t1 = np.cross(n, [1.0, 0.0, 0.0])
            t1 /= np.linalg.norm(t1)
            t2 = np.cross(n, t1)
            n_des = n_des / np.linalg.norm(n_des)
            tilt = np.cross(n, n_des)  # rotation that takes n to n_des (small angles)
            w = np.array([0.3, 0.3, 1.0])  # staying over the same spot matters less than height
            J = np.vstack([w[:, None] * jp[:, self.vadr], 0.1 * t1 @ jr[:, self.vadr], 0.1 * t2 @ jr[:, self.vadr]])
            e = np.concatenate([w * (p_des - p), [0.1 * t1 @ tilt, 0.1 * t2 @ tilt]])
            free = np.ones(7, bool)
            for _ in range(3):  # joints at a limit that would be pushed further out are taken out and it is solved again
                Jf = J[:, free]
                dq = np.zeros(7)
                dq[free] = Jf.T @ np.linalg.solve(Jf @ Jf.T + 1e-5 * np.eye(5), e)
                dq *= min(1.0, 0.03 / max(np.abs(dq).max(), 1e-9))  # small steps: stay on the same arm posture
                out = free & (((self.q + dq) < self.lo) | ((self.q + dq) > self.hi))
                if not out.any():
                    break
                free &= ~out
            self.q = np.clip(self.q + dq, self.lo, self.hi)
        return self.q


class BallView:
    """What the controller knows about the ball: the truth, or a late sample every frame flown forward."""

    def __init__(self, fps, delay):
        self.fps, self.delay = fps, delay
        self.hist = []  # (t, pos, vel) samples
        self.next = 0.0

    def see(self, t, p, v):
        if not self.fps:
            return p, v
        if t >= self.next:
            self.hist.append((t, p.copy(), v.copy()))
            self.next += 1.0 / self.fps
        usable = [s for s in self.hist if s[0] <= t - self.delay]
        self.hist = self.hist[-8:]
        if not usable:
            return None
        ts, ps, vs = usable[-1]
        dt = t - ts
        return ps + vs * dt + np.array([0, 0, -0.5 * G * dt * dt]), vs + np.array([0, 0, -G * dt])


def run(height_mm=100.0, seconds=10.0, restitution=0.8, offset_mm=(0.0, 0.0), push_mm_s=(0.0, 0.0), control=True,
        from_rest=False, fps=0.0, delay=0.0, video=None, slow=1.0, k0=0.12, k1=0.35, kp_tilt=1.0, kd_tilt=0.35,
        max_tilt=0.12, quiet=False):
    sim = Sim()
    m, d = sim.m, sim.d
    set_bounce(m, restitution)
    sim.set_pose(LEVEL)
    for _ in range(int(0.6 / m.opt.timestep)):
        mujoco.mj_step(m, d)
    ik = BladeIK(sim)
    sid = m.site("blade_centre").id
    # The simulated servos sag a little under the paddle's weight. On the real arm "level" is taught with that sag
    # in it; here the same is done by asking for a little more height and tilt, found by settling twice.
    lift, lean = np.zeros(3), np.zeros(3)
    for _ in range(3):
        for _ in range(int(0.5 / m.opt.timestep)):
            d.ctrl[:7] = ik.solve(ik.home_p + lift, ik.home_n + lean)
            mujoco.mj_step(m, d)
        lift += ik.home_p - d.site_xpos[sid]
        lean += ik.home_n - d.site_xmat[sid].reshape(3, 3)[:, 2]
    start_h = 0.0 if from_rest else height_mm / 1000
    sim.place_ball(offset_mm[0] / 1000, offset_mm[1] / 1000)
    d.qpos[sim.ball_q + 2] += start_h
    d.qvel[sim.ball_v:sim.ball_v + 2] = np.array(push_mm_s) / 1000
    mujoco.mj_forward(m, d)
    rest_z = ik.home_p[2] + BALL_R  # ball centre when it lies on the blade at home
    e_want = G * height_mm / 1000
    view = BallView(fps, delay)
    ball_geom, blade, table = m.geom("ball").id, m.geom("blade").id, m.geom("table").id

    renderer = cam = None
    frames = []
    if video:
        renderer = mujoco.Renderer(m, 480, 640)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = (ik.home_p[0], ik.home_p[1], ik.home_p[2] + 0.04)
        cam.distance, cam.azimuth, cam.elevation = 0.62, 115, -8
    dt = m.opt.timestep
    out = {"bounces": 0, "apex_mm": [], "hit_mm": [], "end": "time", "t": 0.0, "peak_torque": np.zeros(7), "stroke_mm": [0.0, 0.0]}
    touching_prev, apex, next_frame, dz, n_des, launch_t = False, 0.0, 0.0, 0.0, np.array([0.0, 0.0, 1.0]), None
    for k in range(int(seconds / dt)):
        t = k * dt
        bp, bv = d.qpos[sim.ball_q:sim.ball_q + 3], d.qvel[sim.ball_v:sim.ball_v + 3]
        if control and k % 4 == 0:  # 500 Hz
            seen = view.see(t, bp, bv)
            if seen is not None:
                p, v = seen
                h = max(p[2] - rest_z, 0.0)
                energy = G * h + 0.5 * v[2] ** 2
                if from_rest and energy < 0.05 * e_want and launch_t is None and t > 0.3:
                    launch_t = t
                if launch_t is not None and t - launch_t < 0.37:
                    # Launch stroke: dip slowly, then drive up fast and stop; the ball flies on.
                    s = t - launch_t
                    dz = -0.03 * min(s / 0.3, 1.0) if s < 0.3 else -0.03 + 0.04 * min((s - 0.3) / 0.06, 1.0)
                else:
                    launch_t = None if launch_t is not None and energy > 0.2 * e_want else launch_t
                    gain = float(np.clip(k0 + k1 * (e_want - energy), 0.0, 0.5))
                    dz = float(np.clip(-gain * h, -0.04, 0.02))
                e = p[:2] - ik.home_p[:2]
                tilt = np.clip(-(kp_tilt * e + kd_tilt * v[:2]), -max_tilt, max_tilt)
                n_des = np.array([tilt[0], tilt[1], 1.0])
                n_des /= np.linalg.norm(n_des)
            d.ctrl[:7] = ik.solve(ik.home_p + lift + np.array([0, 0, dz]), n_des + lean)
        # DC motor: torque available falls linearly with speed.
        lim = TORQUE_NM * np.clip(1.0 - np.abs(d.qvel[sim.vadr]) / VMAX_RAD_S, 0.05, 1.0)
        m.actuator_forcerange[:7, 0], m.actuator_forcerange[:7, 1] = -lim, lim
        mujoco.mj_step(m, d)
        out["peak_torque"] = np.maximum(out["peak_torque"], np.abs(d.actuator_force[:7]))
        z_blade = d.site_xpos[sid][2] - ik.home_p[2]
        out["stroke_mm"] = [min(out["stroke_mm"][0], z_blade * 1000), max(out["stroke_mm"][1], z_blade * 1000)]
        touching = hit_table = False
        for c in d.contact[:d.ncon]:
            pair = {c.geom1, c.geom2}
            if ball_geom in pair:
                touching |= blade in pair
                hit_table |= table in pair
        apex = max(apex, bp[2] - d.site_xpos[sid][2] - BALL_R)
        if touching and not touching_prev:
            if out["bounces"] or not from_rest:
                out["apex_mm"].append(apex * 1000)
            out["bounces"] += 1
            out["hit_mm"].append(float(np.hypot(*sim.ball_in_blade()[:2])) * 1000)
            apex = 0.0
        touching_prev = touching
        if renderer is not None and t >= next_frame:
            renderer.update_scene(d, cam)
            frames.append(label(renderer.render(), t, out, apex))
            next_frame += 1.0 / (30 * slow)
        out["t"] = t
        if hit_table or bp[2] < 0.03:
            out["end"] = "ball fell off"
            break
    if video and frames:
        import imageio
        imageio.mimsave(video, frames, fps=30, macro_block_size=1)
    if not quiet:
        report(out)
    return out


def label(img, t, out, apex):
    from PIL import Image, ImageDraw
    im = Image.fromarray(img)
    last = f"{out['apex_mm'][-1]:.0f} mm" if out["apex_mm"] else "-"
    ImageDraw.Draw(im).text((10, 8), f"t {t:4.1f} s   hits {out['bounces']}   last bounce height {last}", fill=(255, 255, 255))
    return np.asarray(im)


def report(o):
    a, h = np.array(o["apex_mm"][1:] or [0.0]), np.array(o["hit_mm"] or [0.0])
    print(f"{o['end']} after {o['t']:.1f} s: {o['bounces']} hits")
    print(f"  bounce height: median {np.median(a):.0f} mm (from {a.min():.0f} to {a.max():.0f}), last five {np.round(a[-5:])}")
    print(f"  hit point from the blade centre: median {np.median(h):.0f} mm, furthest {h.max():.0f} mm")
    print(f"  blade travel {o['stroke_mm'][0]:+.0f} to {o['stroke_mm'][1]:+.0f} mm; peak joint torque {np.round(o['peak_torque'], 2)} N m")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--height", type=float, default=100.0, help="bounce height to keep, mm above the blade")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--restitution", type=float, default=0.8, help="share of the speed the ball keeps on a fixed blade")
    ap.add_argument("--offset", type=float, nargs=2, default=[0.0, 0.0], help="start off the centre, mm (world x y)")
    ap.add_argument("--push", type=float, nargs=2, default=[0.0, 0.0], help="sideways start speed, mm/s")
    ap.add_argument("--no-control", action="store_true", help="hold the paddle still")
    ap.add_argument("--from-rest", action="store_true", help="start with the ball lying on the blade")
    ap.add_argument("--fps", type=float, default=0.0, help="ball seen only this often (0 = always)")
    ap.add_argument("--delay", type=float, default=0.0, help="and this late, s")
    ap.add_argument("--video")
    ap.add_argument("--slow", type=float, default=1.0, help="slow-motion factor")
    a = ap.parse_args()
    run(a.height, a.seconds, a.restitution, a.offset, a.push, not a.no_control, a.from_rest, a.fps, a.delay, a.video, a.slow)
