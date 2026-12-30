# PingPongSimBot

A robot arm balances a ping-pong ball on a paddle. A camera on the wrist watches the ball; when the ball rolls away
from the centre, the wrist tilts the paddle to bring it back. About 30 times a second.

It is a small, complete control project: **see → locate → decide → move**. You can run all of it in simulation on a
laptop, read it in an afternoon, and then run the same program on the real arm.

![Balance screen: ball on the blade, live tuning, statistics](docs/screenshots/balance.png)

## Try it now (no robot needed)

You need Linux and [Rust](https://rustup.rs).

```bash
sudo apt install protobuf-compiler libclang-dev libudev-dev   # needed once, by two dependencies
cargo run -- --sim
```

This opens the app on a **simulated** arm, ball and camera. Nothing real moves.

1. Press **Enter** to open *Balance*, then **Space** to start.
2. Press **b** to drop a ball on the paddle. Press it again whenever the ball falls off.
3. Select a gain with **↑↓** and change it with **←→** while the ball is balancing. Watch what happens.
4. **?** shows the keys of the screen you are on. **Esc** goes back, **q** quits.

## How it works

Every camera frame goes through five steps. Each step is one small file.

| Step | Idea | Code |
|---|---|---|
| 1. **See** | Find the orange blob in the picture → ball position in *pixels*. | [`src/vision.rs`](src/vision.rs) |
| 2. **Locate** | Turn pixels into *millimetres on the blade* (the camera looks at a slant), smooth the position and estimate the ball's speed. | [`src/estimator.rs`](src/estimator.rs) |
| 3. **Decide** | PD controller: the further out and the faster the ball, the more the blade tilts against it. | [`src/control.rs`](src/control.rs) |
| 4. **Move** | Work out which angles of the 3 wrist joints give that tilt. | [`src/kinematics.rs`](src/kinematics.rs) |
| 5. **Act** | Send the goal positions to the servos. | [`src/arm.rs`](src/arm.rs), [`src/bus.rs`](src/bus.rs) |

Three files join the steps together:

| | | |
|---|---|---|
| the **brain** | runs steps 2–4 for one frame; pure logic, no hardware | [`src/balance.rs`](src/balance.rs) |
| the **body** | gives frames, takes goals: the real arm, or the simulator | [`src/plant.rs`](src/plant.rs), [`src/sim.rs`](src/sim.rs) |
| the **loop** | passes frames from the body to the brain and goals back; writes the log | [`src/run.rs`](src/run.rs) |

Because the brain only ever talks to "a body", the same controller runs on the robot, in the simulator and in the
tests.

## Learn it step by step

Six short programs, each one file, meant to be read and changed. They take a minute each.

| | Run it | What you learn |
|---|---|---|
| 1 | `cargo run --example lesson1_ball_and_tilt` | Tilt sets the ball's *acceleration*. P alone swings for ever; D brakes; a late reaction limits how hard you may brake. No library code. |
| 2 | `cargo run --example lesson2_pixels_to_millimetres` | Why a pixel is not a fixed distance, and how 5 marks on the blade fix that (a homography). |
| 3 | `cargo run --example lesson3_balance_in_simulation` | The real controller on the simulated robot in 80 lines: body, brain, loop, and changing a gain while it runs. |
| 4 | `cargo run --example lesson4_follow_a_figure` | The target does not have to stand still: roll the ball round a circle, and see why a faster circle is harder. |
| 5 | `cargo run --example lesson5_flick_and_recover` | Put a number on "how good is this controller": kick the ball and time the recovery. |
| 6 | `cargo run --example lesson6_how_high_is_the_ball` | Height from one camera: a lifted ball seems to move away but does not shrink. |

Then go back to the app (`cargo run -- --sim`) and try these:

- Set `kd` to 0. How long does the ball stay on? Why? (Lesson 1, run 1.)
- Raise `kp` until the ball is lost. What do you see just before?
- Set every `slop` to 0. The simulated servos have play in their gears like the real ones: what changes in *wobble*?
- Press **f** while the ball balances: it rolls a circle, then a figure of eight. Make the lap shorter (*figure lap*)
  until the ball falls off.
- Press **k** to kick the ball. Which `kd` gives the shortest recovery? Is it the one with the smallest wobble?
- After a run, open *Results* and compare two runs with `c`.
- Open *Calibrate* and press **Space**: the simulated ball visits the 5 marks by itself. Look at the error per mark.
  Save with Enter, open *Camera*, and lift the ball with **u**: watch where it seems to go, and the height.

After that, read the code in the order of the table above; [`src/lib.rs`](src/lib.rs) has the same map. `cargo test`
runs 42 tests, among them the full controller balancing the simulated ball and rolling it round a circle.

## Words you will meet

| Word | Meaning |
|---|---|
| **blade** | The round, flat part of the paddle. Positions on it are in mm from its centre: x sideways, y away from the handle. |
| **tick** | One step of a servo's position sensor. 4096 ticks per turn, so 1 tick ≈ 0.09°. |
| **M1 … M8** | The arm's 8 servos, from the base up. M5, M6, M7 are the wrist (the only joints that move while balancing). M8 is the gripper. |
| **level pose** | The arm pose in which the blade is flat. Taught by hand; it is the controller's "zero tilt". |
| **camera map** | The pixel → blade-millimetre conversion (a homography), measured with the ball on 5 marks. |
| **axes** | Which way the ball rolls when the wrist tilts each way. Measured, so nobody has to know how the paddle sits in the gripper. |
| **kp, kd, ki** | The controller's gains: push back (per mm of offset), brake (per mm/s of speed), slowly cancel a steady offset. |
| **deadband** | A small zone around the centre where the controller leaves a slow ball alone. |
| **slop** | Play in the servo gears (backlash). The goal is pushed a little further on each reversal to take it up. |
| **figure** | A path for the ball to roll along (circle, figure of eight): the point the controller holds the ball at moves. |
| **recovery time** | After a push, how long until the ball is back at its target and calm. A number to tune against. |
| **plant** | Control engineers' word for the thing being controlled: here the arm, the ball and the camera. |
| **ARMED** | The app's safety switch (`a`). Nothing moves the real arm unless it is on; it switches off after 30 s. |
| **station** | The NormaCore service that normally owns the arm. It must be stopped while this program runs. |

## On the real robot

The app is the same; start it without `--sim`. The **Next** line on its Home screen names the step you are at:

stop the station → teach **level** and the **grip** (*Pose*) → check the ball is seen (*Camera*) → camera map and axes
(*Calibrate*) → *Balance*.

[docs/robot.md](docs/robot.md) has the build on the Raspberry Pi, the session step by step, the calibrations and the
safety rules. Read it before the arm moves.

## More

| | |
|---|---|
| [docs/app.md](docs/app.md) | every screen and key of the app, with screenshots; the four line commands |
| [docs/robot.md](docs/robot.md) | the real arm: build, first session, calibrations, safety, design choices |
| [docs/throw.md](docs/throw.md) | a fun extra: the arm throws the ball back |
| [docs/2026-11-19-first-real-balance.md](docs/2026-11-19-first-real-balance.md) | the first real run (125 s) and what its log showed |
| [config/paddle.example.toml](config/paddle.example.toml) | every setting, with a comment |
| `tools/analyze_run.py <csv>` | statistics of a run log (the Results screen shows the same) |
| `tools/tune_sim.py` | a 2-axis simulation fitted to the real run; grid-searches gains |
| `tools/throw_sim.py` | the throw in MuJoCo |
| `tools/tui_drive.py` | runs the app headless and takes the screenshots |
| `tools/station_read_positions.py` | reads the servo positions through a running station (read-only) |
| `data/` | logs from the real arm, starting with the first run |

The rest of the code, around the core: [`src/config.rs`](src/config.rs) (`paddle.toml`), [`src/calib.rs`](src/calib.rs)
(axis calibration), [`src/figure.rs`](src/figure.rs), [`src/flick.rs`](src/flick.rs), [`src/throw.rs`](src/throw.rs), [`src/analysis.rs`](src/analysis.rs) (run statistics),
[`src/tui/`](src/tui) (the app, one file per screen) and [`src/cli.rs`](src/cli.rs) (the line commands).

Background: [RoboSim #69](https://github.com/spinworks-tech/RoboSim/issues/69) (ping-pong sim2real),
[#73](https://github.com/spinworks-tech/RoboSim/issues/73) (the paddle), and
[ElRobotSysId](https://github.com/robomotic/ElRobotSysId) (servo identification).

## License

Apache License 2.0, see [LICENSE](LICENSE).
