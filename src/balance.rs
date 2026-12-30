//! The **brain**: what to do with each camera frame. Pure logic, no hardware, no clock of its own.
//!
//! [`Balancer::on_frame`] takes one [`Detection`] (where the camera saw the ball) and returns an [`Action`]
//! (what the wrist should do) plus [`Telemetry`] (everything worth plotting). Inside, in order:
//!
//! 1. pixel -> blade millimetres (`estimator::Homography`)
//! 2. smooth the position, estimate the velocity, look ahead past the delay (`estimator::AlphaBeta`)
//! 3. PD(+I): ball offset and speed -> wanted blade tilt (`control::BallPid`)
//! 4. blade tilt -> the 3 wrist joints ([`WristCtl`], using `kinematics::WristModel`)
//!
//! Because it is pure, the same code runs on the real arm, in the simulator and in the unit tests.
//! The body it drives is in `plant.rs`; the loop that joins the two is in `run.rs`.

use crate::arm::{joint_rad, wrist_of};
use crate::config::{Config, ControlConfig, N_MOTORS, WRIST};
use crate::control::{AxesMap, Backlash, BallPid};
use crate::estimator::{AlphaBeta, CameraGeometry, Homography};
use crate::kinematics::WristModel;
use crate::vision::Detection;
use anyhow::{Context, Result};
use nalgebra::Vector2;
use std::time::Instant;

// ---------------------------------------------------------------------------------------------------------------
// Wrist solver wrapper.

/// Blade tilt in -> clamped wrist ticks out (with slop compensation on the sent goal).
#[derive(Clone)]
pub struct WristCtl {
    pub model: WristModel,
    level_rad: [f64; 3],
    level_ticks: [u16; 3],
    range: [u16; 3],
    cmd_rad: [f64; 3],
    backlash: [Backlash; 3],
}

impl WristCtl {
    pub fn new(cfg: &Config, level: &[u16; N_MOTORS]) -> Self {
        let q = joint_rad(cfg, level);
        let level_rad = [q[4], q[5], q[6]];
        Self {
            model: WristModel::new(&q, cfg.joints.wrist_weight, cfg.control.damping),
            level_rad,
            level_ticks: wrist_of(level),
            range: cfg.joints.wrist_range_ticks,
            cmd_rad: level_rad,
            backlash: Default::default(),
        }
    }

    pub fn reset(&mut self) {
        self.cmd_rad = self.level_rad;
        for b in &mut self.backlash {
            b.reset();
        }
    }

    /// Solver tilt (u, v) in rad -> wrist goal ticks, clamped around the level pose.
    pub fn ticks_for(&mut self, cfg: &Config, uv: Vector2<f64>) -> [u16; 3] {
        let target = uv.map(f64::sin);
        let q = self.model.solve(&self.cmd_rad, target, &self.level_rad, cfg.control.null_space_gain);
        let mut out = [0u16; 3];
        for k in 0..3 {
            let j = WRIST[k];
            let lo = (self.level_ticks[k] as f64 - self.range[k] as f64).max(0.0);
            let hi = (self.level_ticks[k] as f64 + self.range[k] as f64).min(4095.0);
            let t = cfg.rad_to_tick(j, q[k]).clamp(lo, hi);
            // The model keeps the uncompensated angle; only the goal sent to the servo gets the slop offset.
            self.cmd_rad[k] = cfg.tick_to_rad(j, t);
            let sent = self.backlash[k].apply(t, cfg.control.backlash_ticks[k]);
            out[k] = sent.clamp(lo, hi).round() as u16;
        }
        out
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Balancer.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    WaitBall,
    Balance,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Action {
    /// Keep the current goals.
    Hold,
    SendWrist([u16; 3]),
    /// Smoothly back to level; call [`Balancer::returned_to_level`] afterwards.
    ReturnToLevel(String),
}

#[derive(Debug, Clone)]
pub struct Telemetry {
    pub t: Instant,
    pub seq: u64,
    pub phase: Phase,
    pub paused: bool,
    /// Raw ball position on the blade (mm), if seen this frame.
    pub ball: Option<Vector2<f64>>,
    pub ball_px: Option<Vector2<f64>>,
    pub area: u32,
    pub n_blobs: u32,
    pub detect_ms: f64,
    /// Height of the ball above the blade (mm) from its size in the picture, if that is calibrated.
    pub height_mm: Option<f64>,
    /// Filtered position / velocity (mm, mm/s).
    pub pos: Vector2<f64>,
    pub vel: Vector2<f64>,
    /// Where the controller is holding the ball (blade mm): the centre, a throw aim, or a point on a figure.
    pub target: Vector2<f64>,
    /// Commanded blade tilt (rad, blade frame) and solver tilt (u, v).
    pub tilt: Vector2<f64>,
    pub uv: Vector2<f64>,
    /// Seconds in the current balance (0 when waiting) and the longest so far.
    pub balance_s: f64,
    pub longest_s: f64,
    /// One-off message for this frame ("ball detected", "ball lost after 12.3 s", ...).
    pub event: Option<String>,
}

pub struct Balancer {
    pub cfg: Config,
    h: Homography,
    /// Camera position and the ball's size at the blade centre, for the height estimate. None if not calibrated.
    size: Option<(CameraGeometry, f64)>,
    axes: AxesMap,
    pub wrist: WristCtl,
    pid: BallPid,
    filt: AlphaBeta,
    phase: Phase,
    paused: bool,
    seen: u32,
    last_seen: Option<Instant>,
    last_t: Option<Instant>,
    uv: Vector2<f64>,
    balance_start: Option<Instant>,
    longest: f64,
    /// Where the controller holds the ball (blade mm). The centre, except while aiming a throw.
    target: Vector2<f64>,
    /// How fast the target itself moves (mm/s): zero, except while following a figure.
    target_vel: Vector2<f64>,
    /// Tilt cap while steering to a target away from the centre (rad).
    target_max_tilt: Option<f64>,
}

/// Image map and axes from the config (axes normalised if configured).
pub fn calibration(cfg: &Config) -> Result<(Homography, AxesMap)> {
    let h = cfg
        .camera
        .homography
        .map(|h| Homography::from_row_major(&h))
        .context("no camera map in the config: do it on the Calibrate screen")?;
    let axes = AxesMap::from_row_major(&cfg.camera.axes.context("no axes calibration in the config: do it on the Calibrate screen (t)")?);
    Ok((h, if cfg.camera.axes_normalize { axes.normalized() } else { axes }))
}

impl Balancer {
    pub fn new(cfg: Config) -> Result<Self> {
        let level = cfg.level()?;
        let (h, axes) = calibration(&cfg)?;
        Ok(Self {
            wrist: WristCtl::new(&cfg, &level),
            pid: BallPid::new(cfg.control.clone()),
            filt: AlphaBeta::new(cfg.control.alpha, cfg.control.beta),
            size: CameraGeometry::from_homography(&h).zip(cfg.camera.ball_area_centre),
            cfg,
            h,
            axes,
            phase: Phase::WaitBall,
            paused: false,
            seen: 0,
            last_seen: None,
            last_t: None,
            uv: Vector2::zeros(),
            balance_start: None,
            longest: 0.0,
            target: Vector2::zeros(),
            target_vel: Vector2::zeros(),
            target_max_tilt: None,
        })
    }

    pub fn axes(&self) -> &AxesMap {
        &self.axes
    }

    pub fn phase(&self) -> Phase {
        self.phase
    }

    pub fn longest(&self) -> f64 {
        let cur = if self.phase == Phase::Balance { self.balance_start.map_or(0.0, |s| s.elapsed().as_secs_f64()) } else { 0.0 };
        self.longest.max(cur)
    }

    /// Live tuning: new gains take effect on the next frame; the filter and PID keep their state.
    pub fn set_control(&mut self, c: ControlConfig) {
        self.pid.set_cfg(c.clone());
        self.filt.set_gains(c.alpha, c.beta);
        self.cfg.control = c;
    }

    /// Hold the ball at `t` (blade mm) instead of the centre.
    pub fn set_target(&mut self, t: Vector2<f64>) {
        if (t - self.target).norm() > 1e-9 {
            // The integral was built up against the old setpoint; it would fight the new one.
            self.pid.reset_integral();
        }
        self.target = t;
        self.target_vel = Vector2::zeros();
        self.target_max_tilt = (t.norm() > 1e-9).then(|| self.cfg.throw.aim_max_tilt_deg.to_radians());
    }

    /// Follow a target that moves (a figure): call every frame with where it is now and how fast it moves.
    /// The brake then acts on the ball's speed *relative to the target*, so it does not fight the motion.
    /// Unlike [`Self::set_target`], the integral is kept: the target only moves a little each frame.
    pub fn set_moving_target(&mut self, pos: Vector2<f64>, vel: Vector2<f64>, max_tilt_rad: f64) {
        self.target = pos;
        self.target_vel = vel;
        self.target_max_tilt = Some(max_tilt_rad);
    }

    pub fn target(&self) -> Vector2<f64> {
        self.target
    }

    pub fn set_paused(&mut self, p: bool) {
        self.paused = p;
    }

    /// Camera pixel -> blade mm (the calibrated homography).
    pub fn px_to_mm(&self, px: Vector2<f64>) -> Vector2<f64> {
        self.h.apply(px)
    }

    /// The ball is about to be thrown: close the balance segment (counts toward the longest balance).
    pub fn end_for_throw(&mut self) {
        self.end_balance();
    }

    /// Call after the plant finished a [`Action::ReturnToLevel`].
    pub fn returned_to_level(&mut self) {
        self.wrist.reset();
        self.pid.reset();
        self.filt.reset();
        self.uv = Vector2::zeros();
        self.seen = 0;
        self.phase = Phase::WaitBall;
    }

    fn end_balance(&mut self) -> f64 {
        let held = self.balance_start.take().map_or(0.0, |s| s.elapsed().as_secs_f64());
        self.longest = self.longest.max(held);
        held
    }

    /// `current_wrist` = goals the servos were last sent (to skip tiny changes).
    pub fn on_frame(&mut self, det: &Detection, current_wrist: [u16; 3]) -> (Action, Telemetry) {
        let c = &self.cfg;
        let dt = self.last_t.map_or(1.0 / c.camera.fps as f64, |l| det.t.saturating_duration_since(l).as_secs_f64());
        self.last_t = Some(det.t);
        let ball = det.blob.map(|b| self.h.apply(b.px));
        let height_mm = match (ball, det.blob, self.size) {
            (Some(p), Some(b), Some((cam, area_at_centre))) => Some(cam.ball_height_mm(p, b.area as f64, area_at_centre)),
            _ => None,
        };
        // A ball that looks clearly above the blade is still in someone's hand: don't count it as "on the paddle".
        let held = self.phase == Phase::WaitBall && height_mm.is_some_and(|h| h > c.safety.held_above_mm);
        let accel = self.axes.accel_mm_s2(self.uv);
        if let Some(p) = ball {
            self.last_seen = Some(det.t);
            self.seen = if held { 0 } else { self.seen + 1 };
            self.filt.update(p, dt, if self.phase == Phase::Balance { accel } else { Vector2::zeros() });
        } else {
            self.seen = 0;
        }

        let mut event = None;
        let mut action = Action::Hold;
        match self.phase {
            Phase::WaitBall => {
                if !self.paused && self.seen >= c.safety.ball_confirm_frames {
                    self.phase = Phase::Balance;
                    self.balance_start = Some(det.t);
                    self.pid.reset();
                    event = Some("ball detected, balancing".to_string());
                }
            }
            Phase::Balance => {
                let lost = self.last_seen.map_or(true, |s| det.t.saturating_duration_since(s).as_secs_f64() > c.safety.ball_lost_s);
                let edge = self.filt.pos.norm() > c.safety.edge_radius_mm;
                if lost || edge || self.paused {
                    let why = if self.paused { "paused" } else if lost { "ball lost" } else { "ball at the edge" };
                    let held = self.end_balance();
                    let msg = format!("{why} after {held:.1} s; back to level");
                    event = Some(msg.clone());
                    action = Action::ReturnToLevel(msg);
                } else {
                    let ahead = c.control.predict_ms / 1e3;
                    let p = self.filt.predict(ahead, accel);
                    let v = self.filt.vel + accel * ahead;
                    let mut blade_tilt = self.pid.step(p - self.target, v - self.target_vel, dt);
                    if let Some(m) = self.target_max_tilt {
                        if blade_tilt.norm() > m {
                            blade_tilt *= m / blade_tilt.norm();
                        }
                    }
                    self.uv = self.axes.blade_to_uv(blade_tilt);
                    let goal = self.wrist.ticks_for(&self.cfg, self.uv);
                    let step = (0..3).map(|k| (goal[k] as i32 - current_wrist[k] as i32).abs()).max().unwrap_or(0);
                    if step >= self.cfg.control.min_goal_step_ticks as i32 {
                        action = Action::SendWrist(goal);
                    }
                }
            }
        }
        let tele = Telemetry {
            t: det.t,
            seq: det.seq,
            phase: self.phase,
            paused: self.paused,
            ball,
            ball_px: det.blob.map(|b| b.px),
            height_mm,
            area: det.blob.map_or(0, |b| b.area),
            n_blobs: det.n_blobs,
            detect_ms: det.detect_ms,
            pos: self.filt.pos,
            vel: self.filt.vel,
            target: self.target,
            tilt: self.pid.out,
            uv: self.uv,
            balance_s: self.balance_start.map_or(0.0, |s| det.t.saturating_duration_since(s).as_secs_f64()),
            longest_s: self.longest,
            event,
        };
        (action, tele)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The throw aim keeps working as before figures were added: a fixed target, capped by the throw's tilt limit.
    #[test]
    fn a_throw_aim_is_a_fixed_target_with_the_throw_tilt_cap() {
        let cfg = Config::example();
        let mut bal = Balancer::new(cfg.clone()).unwrap();
        bal.set_target(Vector2::new(0.0, 20.0));
        assert_eq!(bal.target(), Vector2::new(0.0, 20.0));
        assert_eq!(bal.target_vel, Vector2::zeros());
        assert_eq!(bal.target_max_tilt, Some(cfg.throw.aim_max_tilt_deg.to_radians()));
        // A figure in between must not leave its velocity or cap behind.
        bal.set_moving_target(Vector2::new(5.0, 0.0), Vector2::new(0.0, 30.0), 0.01);
        bal.set_target(Vector2::zeros());
        assert_eq!(bal.target_vel, Vector2::zeros());
        assert_eq!(bal.target_max_tilt, None);
    }

    /// A ball held just above the paddle looks bigger than one lying on it: balancing waits until it is put down.
    #[test]
    fn balancing_waits_while_the_ball_is_held_above_the_blade() {
        use crate::vision::Blob;
        let cfg = Config::example();
        let mut bal = Balancer::new(cfg.clone()).unwrap();
        let (cam, a0) = bal.size.expect("the example config has the ball size");
        let to_px = bal.h.inverse().unwrap();
        let t0 = Instant::now();
        let frame = |bal: &mut Balancer, i: u32, lifted: f64| {
            let (apparent, area) = cam.appearance(Vector2::new(5.0, -5.0), lifted, a0);
            let blob = Blob { px: to_px.apply(apparent), area: area.round() as u32, hsv: [15.0, 150.0, 130.0] };
            let det = Detection { seq: i as u64, t: t0 + std::time::Duration::from_millis(33 * i as u64), blob: Some(blob), n_blobs: 1, detect_ms: 0.2 };
            bal.on_frame(&det, [0; 3]).1
        };
        for i in 0..30 {
            let tele = frame(&mut bal, i, 10.0);
            assert_eq!(tele.phase, Phase::WaitBall, "started while the ball was held 10 mm up");
            assert!((tele.height_mm.unwrap() - 10.0).abs() < 0.5);
        }
        let mut started = false;
        for i in 30..50 {
            started |= frame(&mut bal, i, 0.0).phase == Phase::Balance;
        }
        assert!(started, "did not start after the ball was put down");
    }
}
