# On the real robot

Everything here assumes the ElRobot follower arm on a NormaCore station (Raspberry Pi 4), a U20CAM wrist camera and the
v2 paddle in the gripper. Try the [simulation](../README.md#try-it-now-no-robot-needed) first: the app is the same.

## Build on the Pi

```bash
curl https://sh.rustup.rs -sSf | sh -s -- -y --profile minimal
sudo apt install protobuf-compiler libclang-dev libudev-dev   # st3215 build.rs, v4l bindgen, serial
cargo build --release            # first build ~5 min on a Pi 4
```

Or download a prebuilt Raspberry Pi 4/5 (aarch64) binary from the
[Releases](https://github.com/robomotic/PingPongSimBot/releases) page (`paddle-balance-aarch64-linux` + `.sha256`). It
needs glibc ≥ 2.39 (Debian 13 / Raspberry Pi OS trixie, Ubuntu 24.04+) and no other libraries.

`st3215` (the ST3215 packet codec) comes from [norma-core](https://github.com/norma-core/norma-core) as a pinned git
dependency.

## First session, step by step

Start `target/release/paddle-balance` in the folder that holds (or will hold) `paddle.toml`. The **Next** line on the Home
screen always names the step you are at. Anything that moves the arm needs **ARMED** (`a`), which switches itself off
after 30 s without a key. **Ctrl-C is the emergency stop on every screen.**

| # | Screen | What you do | Saved as |
|---|---|---|---|
| 1 | Home | `x`: stop the NormaCore station (asks first). It owns the servo bus and the camera; the servos keep holding their pose. The camera is re-attached and the bus checked for you. | – |
| 2 | Pose | Make the blade flat: put a bubble level (or a phone) on it, select a joint with ↑↓, move it with ←→. `L` saves **level**. Move to a comfortable parking pose, `R` saves **rest**. | `poses.level`, `poses.rest` |
| 3 | Pose | Select M8, close the gripper on the paddle until it holds firmly (watch the load), `G` saves the **grip**. | `poses.grip` |
| 4 | Camera | Put the ball on the blade. It should be marked in the picture; `m` shows which pixels match the colour range. Tune if needed, `s` saves. | `camera.hsv_*`, `camera.exposure` |
| 5 | Calibrate | **Camera map**: put the ball on each of the 5 marks; each is captured when the ball is still. Enter saves. | `camera.homography` |
| 6 | Calibrate | **Axes**: `a` to arm, `t`. The wrist tilts 3° each way and the screen measures where the ball rolls. Enter saves. | `camera.axes` |
| 7 | Balance | `a`, Space, wait for "level", put the ball on the blade. Tune with the arrows; `s` saves. Esc stops. | `control.*` |
| 8 | Results | Compare the run with earlier ones. | – |
| 9 | Home | `q`: the app offers to start the station again. | – |

Each run writes `paddle_logs/run_<stamp>.csv` (one row per camera frame, with the gains that were active).

Wi-Fi drops end an SSH session and the app with it; running inside `tmux` avoids that.

## Calibrations: what they are and when to redo them

The camera sits on the wrist and sees the blade at a slant, so a pixel doesn't map to a fixed distance on the blade:
about 3.0 px/mm sideways but only about 0.66 px/mm near/far. Two calibrations turn what the camera sees into tilt commands.

| Calibration | What it measures | How (Calibrate screen) | Stored as | Redo when |
|---|---|---|---|---|
| **Camera map** | The pixel → blade-millimetre conversion (a homography). The controller needs the ball's position in mm from the centre, not in pixels. | With the paddle at level, draw 5 marks on the blade: the centre and ±40 mm (or ±50) on two perpendicular lines. Put the ball on each mark. It is captured automatically once it has been still for about 1 s. The screen fits the map and shows the error at each mark (under 3 mm is good). Enter saves. | `camera.homography` | the camera moves on the wrist, the paddle shifts or rotates in the gripper, or a new paddle |
| **Axes** | Which way the ball rolls when the solver tilts each blade axis. | `t` (needs ARMED): the wrist tilts 3° per axis and the screen measures where the ball rolls. Enter saves. | `camera.axes` | after a new camera map, or if the ball runs away instead of being corrected |

The **level pose** (Pose screen, `L`) is not a camera calibration but just as important: the controller treats it as
"flat". If the ball keeps settling off centre on the same side in every run, level is probably off by about 1°. Fix the
pose and save it with `L`, or use a small `ki`.

## Safety

- A run only starts if every joint is within 150 ticks of the saved rest pose or of the level pose.
- M5–M7 are clamped to ±250 ticks around level, and the tilt to ±10° (slew 60°/s).
- Ball lost for 0.5 s, or more than 65 mm out → back to level and wait for the ball.
- No camera frame for 1 s, or 3 failed servo reads in a row → stop and return.
- Ctrl-C, and any error, always ends with a smooth move back to the start pose.
- Manual moves on the Pose screen stay within `safety.pose_limit_ticks` of level, so the arm stays above the table.
- M8 (gripper) is moved only on the Pose screen, and at startup to re-apply the saved grip (only if within 60 ticks of
  where it is). It never moves while balancing.

## Why it talks to the bus directly

Going through the NormaCore station adds about 160 ms of delay and stalls of up to 580 ms
([norma-core#185](https://github.com/norma-core/norma-core/issues/185)). This program owns the follower's serial port, so frame →
goal written takes about 3 ms. The station must be stopped while it runs. Servo torque stays on when the station stops, so the arm
holds its pose.

## Using 3 wrist joints with little effort

The wrist is roll-pitch-roll (M5, M6, M7) and the ball needs only 2 tilt angles. A weighted, damped pseudo-inverse uses the joints
that cost least: M5 moves the most mass, so it has the highest weight. A null-space term pulls the spare direction back to the
level pose.

Other measures that save energy:
- no new goal while the ball is within 4 mm of the centre and nearly still;
- goals that change by under 2 ticks are skipped;
- moderate servo acceleration;
- M1–M4 hold still.

Each run prints the mean wrist current.
