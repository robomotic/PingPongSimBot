# The full-screen app, screen by screen

`paddle-balance` with no arguments opens a keyboard-driven app; `paddle-balance --sim` runs it on a **simulated arm and
ball**, so nothing moves and no hardware is needed. The simulator is fitted to the real arm's measured servo lag, dead zones and
camera noise.

| Screen | What it does |
|---|---|
| **Balance** | Space starts (from rest or level → level → wait for the ball → balance). It shows the blade from above with the ball, its trail and the tilt arrow; a **live tuning** panel (↑↓ choose, ←→ change, applied at once; "start here" settings first, and a plain sentence on what the selected one does); live statistics (offset, wobble Hz/mm, servo lag, current, latency, deadband); the distance-from-centre sparkline; and a status log. `0`/`1`/`2` load the presets weak brake / strong brake / strong brake + slop, `f` **rolls the ball along a figure** (circle → figure of eight → off; size and lap time are in the tuning panel; the statistics show how far the ball is off the line), `k` is the **flick test** (simulation: kicks the ball; real arm: flick it with a finger; the time to recover is shown), `s` saves the tuning, `t` **throws the ball back** (see [throw.md](throw.md)), Esc stops and returns to the start pose. |
| **Home** | Station (`x` stop/start, asks first), camera (`c` re-attach after the station), bus (`r` read-only check: servos, voltage, temperature, gripper load), config status. Quitting offers to restart a station the app stopped. |
| **Results** | Every run in `paddle_logs/` and `data/` with its statistics (same as `tools/analyze_run.py`). `c` marks a reference run for a side-by-side comparison with a green/red Δ. |
| **Pose** | All 8 servos live (goal, present, miss, distance from level, load, temperature). ↑↓ joint, ←→ move by 1/5/20 ticks, `l`/`r` go to level/rest (asks first), `L`/`R` save level/rest, `G` save the grip, M8 ←/→ close/open the gripper (steps up to 50 ticks), `t` throw preview without the ball (10/25/50/100 % speed), `T` save the throw end pose. Each joint stays within `safety.pose_limit_ticks` of level, so manual moves stay above the table. The gripper (M8) is in the same table, with automatic back-off above `safety.grip_backoff_load`. |
| **Camera** | Live picture (true-colour half blocks) with the detected ball marked, and a verdict line (good / ball missed / something else matches). `m` switches to the **detector view** (pixels in the colour range turn magenta). ↑↓ ←→ tune hue / saturation / brightness limits, minimum blob size and exposure **live**; `s` saves them. Shows fps, found %, false blobs, the ball's colour, its blade position and, once the camera map is done, its **height above the blade** from its size (simulation: `u`/`o` lift and lower the ball). |
| **Calibrate** | Camera-map wizard: highlights the mark to use, **captures automatically** when the ball has been still for ~1 s, fits the map, shows the error per mark and the ball's size (used for its height), Enter saves. Then `t` (needs ARMED): **axis calibration**, which tilts the wrist 3° per axis, measures where the ball rolls, and shows the directions and a verdict (good if they are 60–120° apart; 90° is ideal); Enter saves. (The joint-sign check is the line command `paddle-balance probe-joints`.) |
| **Servos** | The position-loop **P gain** of every joint, read from the servos (with D, I, max torque and torque limit). ↑↓ joint, ←→ change P, `d` Feetech default 32, `*` copy to M1–M7, `w` write to the servos' EEPROM (needs ARMED, asks first, reads back). Permanent, also for the station and teleop; the station writes 16 again when it freezes a calibration. The follower ships with P 16. |
| System ID | in [ElRobotSysId](https://github.com/robomotic/ElRobotSysId) (needs its table safety area first) |

![Balance screen: ball on the blade, live tuning, statistics](screenshots/balance.png)

<details>
<summary>More screens: Home, Pose, Camera, Calibrate, help overlay, Results comparison</summary>

![Home: station, camera and bus status](screenshots/home.png)

![Pose: joints and gripper, with safe ranges around level](screenshots/pose.png)

![Camera: detector view while tuning the colour range](screenshots/camera-detector.png)

![Calibrate: all five marks captured automatically](screenshots/calibrate.png)

![Help overlay on the Balance screen](screenshots/balance-help.png)

![Results: two simulated runs compared](screenshots/results.png)

</details>

The screenshots come from simulation sessions driven headless by `tools/tui_drive.py` (`p:FILE.png` steps), so they can be
regenerated after UI changes.

Every screen shows one sentence under its title saying what it is for.

Same keys everywhere: ↑↓ select · ←→ adjust · +/- step size · Space main action · Enter confirm · s save · ? help ·
Esc back / q quit · **Ctrl-C emergency stop** (the arm returns to its start pose). Anything that moves the real arm needs the
**ARMED** state (`a`), which switches itself off after 30 s without a key.

Every run log records the active gains (kp, kd, ki, slop, deadband) on each row, so live tuning shows up in Results.

The Home screen also shows a **Next** line: the one thing to do next, worked out from what `paddle.toml` still lacks
(level pose → grip → camera map → axes → ready).

## Line commands

For scripts and SSH sessions without a full-screen terminal. `--sim` works with `run`.

| Command | What it does | Moves the arm? |
|---|---|---|
| `paddle-balance scan` | which servos answer, their position, load, voltage, temperature (`--save-rest` stores the pose as rest) | no |
| `paddle-balance vision-test` | runs the ball detector for 10 s and reports fps and detections (`--snapshot f.ppm` saves a picture) | no |
| `paddle-balance run` | balance without the app: one status line every 2 s, Ctrl-C returns to the start pose | **yes** |
| `paddle-balance probe-joints` | moves M5, M6, M7 one at a time and checks the model's joint signs against the ball's roll | **yes** |

## Figures, flick test and ball height

Three extras on top of plain balancing (issue #6, steps 1–3). All are tested in simulation only so far.

| | What it does | Settings |
|---|---|---|
| **Figure** (`f`) | The point the ball is held at moves round a circle or a figure of eight; the brake acts on the ball's speed relative to that point. A pending throw or a lost ball ends it. | `[figure]`: `radius_mm` (at most 30), `period_s`, `max_tilt_deg` |
| **Flick** (`k`) | Times a disturbance: the clock starts on a burst of ball speed and stops when the ball has been near its target and slow for 0.5 s. Not timed while a figure runs. | `[flick]`: `speed_mm_s` (simulation), `detect_mm_s`, `settle_mm`, `settle_mm_s` |
| **Height** | The ball's size in the picture, compared with the size of a ball lying at the spot it seems to be at, gives its height above the blade. While waiting for a ball, one that looks higher than `safety.held_above_mm` is taken to be still in the hand, and balancing does not start. | `camera.ball_area_centre` (saved with the camera map) |

Limits of the height estimate, from the real arm's logs: steady to about 1 mm for a still ball, several millimetres
while it rolls. A ball more than about 1 cm above the blade leaves the area the detector searches.
