//! Balance a ping-pong ball on a paddle held by a robot arm, with a camera and a PD controller.
//!
//! # Reading order
//!
//! One camera frame travels through the modules in this order. Read them the same way:
//!
//! | Step | Module | What it does |
//! |---|---|---|
//! | 1. See | [`vision`] | camera frame -> orange blob -> ball position in pixels |
//! | 2. Locate | [`estimator`] | pixels -> millimetres on the blade; smooth it and estimate the velocity; height from size |
//! | 3. Decide | [`control`] | PD controller: ball offset and speed -> how much to tilt the blade |
//! | 4. Move | [`kinematics`] | blade tilt -> angles of the 3 wrist joints |
//! | 5. Act | [`arm`], [`bus`] | joint angles -> goal positions sent to the servos |
//!
//! Three modules tie the steps together:
//!
//! - [`balance`]: the **brain**. `Balancer::on_frame` runs steps 2-4 for one frame. Pure logic, no hardware.
//! - [`plant`]: the **body**. The `Plant` trait (frames in, goals out), the real arm, and its safety checks.
//! - [`run`]: the **loop**. `run_loop` feeds frames from a plant to the balancer and its actions back.
//!
//! [`sim`] is a second body: a simulated arm, ball and camera behind the same `Plant` trait, so the brain and the
//! loop can be tried, tested and tuned without the robot.
//!
//! Around that core: [`config`] (`paddle.toml`), [`calib`] (axis calibration), [`throw`] (the throw-back move),
//! [`figure`] (roll the ball along a circle or an 8), [`flick`] (push the ball, time the recovery), [`analysis`] (statistics of a run log), `tui` (the full-screen app) and `cli` (a few line commands).
//!
//! The runnable lessons in `examples/` follow the same path with far less code.

pub mod analysis;
pub mod arm;
pub mod balance;
pub mod bus;
pub mod calib;
pub mod config;
pub mod control;
pub mod estimator;
pub mod figure;
pub mod flick;
pub mod kinematics;
pub mod plant;
pub mod run;
pub mod sim;
pub mod throw;
pub mod vision;

#[cfg(target_os = "linux")]
pub mod cli;
#[cfg(target_os = "linux")]
pub mod tui;
