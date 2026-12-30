//! The **plant**: the body the controller acts on. It delivers camera frames and accepts servo goals.
//!
//! [`Plant`] is the one interface between the controller and the world. Two things implement it:
//! - [`RealPlant`]: the real arm (serial bus) and the wrist camera (V4L2). Linux only.
//! - [`crate::sim::SimPlant`]: a simulated arm, ball and camera, so everything can be tried without hardware.
//!
//! The controller ([`crate::balance::Balancer`]) and the loop ([`crate::run::run_loop`]) never know which one
//! they are talking to.

use crate::bus::MotorState;
use crate::config::{Config, ThrowConfig, N_MOTORS};
use crate::throw::{ThrowPlan, ThrowReport};
use crate::vision::Detection;
use anyhow::{bail, Result};
use std::time::Duration;
#[cfg(target_os = "linux")]
use {crate::config::WRIST, crate::estimator::Homography, std::time::Instant};

#[allow(async_fn_in_trait)]
pub trait Plant {
    /// Short label for logs and the UI ("arm", "sim").
    fn kind(&self) -> &'static str;
    /// Pose of M1..M8 when the run started (returned to at the end).
    fn start_pose(&self) -> [u16; N_MOTORS];
    /// Last goals sent to M1..M7.
    fn cmd(&self) -> [u16; 7];
    /// Next camera detection, or None after `timeout`.
    async fn next_frame(&mut self, timeout: Duration) -> Result<Option<Detection>>;
    async fn send_wrist(&mut self, goals: [u16; 3]) -> Result<()>;
    async fn move_to(&mut self, target: &[u16], secs: f64) -> Result<()>;
    /// State of M5, M6, M7.
    async fn read_wrist(&mut self) -> Result<[MotorState; 3]>;
    /// Simulation only: put a ball on the paddle.
    fn place_ball(&mut self) {}
    /// Simulation only: push the ball, adding `v` (mm/s, blade frame) to its velocity.
    fn kick_ball(&mut self, _v: nalgebra::Vector2<f64>) {}
    /// One fast throw move (see `throw.rs`).
    async fn throw(&mut self, plan: &ThrowPlan, cfg: &ThrowConfig) -> Result<ThrowReport>;
}

/// The real arm and camera. Linux only (V4L2).
#[cfg(target_os = "linux")]
pub struct RealPlant {
    arm: crate::arm::Arm,
    cam: crate::vision::Camera,
    start: [u16; N_MOTORS],
}

#[cfg(target_os = "linux")]
impl RealPlant {
    /// Opens the bus (all joints hold), checks the start pose against `rest`, sets the wrist acceleration and
    /// starts the camera. Nothing moves.
    pub async fn open(cfg: &Config) -> Result<Self> {
        Self::open_with(cfg, true, true).await
    }

    /// `check_rest`: refuse unless the arm is near the rest pose. `roi`: detect only on the blade (needs the camera map;
    /// the axes may still be missing, e.g. during axis calibration).
    pub async fn open_with(cfg: &Config, check_rest: bool, roi: bool) -> Result<Self> {
        use st3215::protocol::RamRegister;
        let h = if roi { cfg.camera.homography.map(|h| Homography::from_row_major(&h)) } else { None };
        let (mut arm, start) = crate::arm::Arm::open(cfg).await?;
        if check_rest {
            check_start_pose(&start, cfg)?;
        }
        let acc: Vec<(u8, u8)> = WRIST.iter().map(|&j| (j as u8 + 1, cfg.bus.wrist_acc)).collect();
        arm.bus.sync_write_u8(RamRegister::Acc, &acc).await?;
        let cam = crate::vision::capture::start(&cfg.camera, h, None)?;
        Ok(Self { arm, cam, start })
    }
}

/// A run may start from the rest pose or the level pose (where it goes first anyway): every joint of M1..M7 within
/// `safety.start_tolerance_ticks` of either. Catches a wrong bus port or an arm left somewhere unexpected.
pub fn check_start_pose(start: &[u16], cfg: &Config) -> Result<()> {
    let tol = cfg.safety.start_tolerance_ticks as i32;
    let poses: Vec<(&str, [u16; N_MOTORS])> =
        [("rest", cfg.poses.rest), ("level", cfg.poses.level)].into_iter().filter_map(|(n, p)| p.map(|p| (n, p))).collect();
    if poses.is_empty() {
        return Ok(());
    }
    // Worst joint against each pose.
    let worst = |p: &[u16; N_MOTORS]| (0..7).map(|j| (j, (start[j] as i32 - p[j] as i32).abs())).max_by_key(|&(_, d)| d).unwrap();
    if poses.iter().any(|(_, p)| worst(p).1 <= tol) {
        return Ok(());
    }
    let detail: Vec<String> = poses
        .iter()
        .map(|(n, p)| {
            let (j, d) = worst(p);
            format!("M{} is {d} ticks from {n}", j + 1)
        })
        .collect();
    bail!(
        "the arm is not at rest or level ({}; limit {}). Go to rest or level on the Pose screen (r / l), or check the bus port.",
        detail.join(", "),
        tol
    )
}

#[cfg(target_os = "linux")]
impl Plant for RealPlant {
    fn kind(&self) -> &'static str {
        "arm"
    }
    fn start_pose(&self) -> [u16; N_MOTORS] {
        self.start
    }
    fn cmd(&self) -> [u16; 7] {
        self.arm.cmd
    }
    async fn next_frame(&mut self, timeout: Duration) -> Result<Option<Detection>> {
        match tokio::time::timeout(timeout, self.cam.rx.changed()).await {
            Ok(Ok(())) => Ok(Some(*self.cam.rx.borrow_and_update())),
            Ok(Err(_)) => bail!("camera thread stopped"),
            Err(_) => Ok(None),
        }
    }
    async fn send_wrist(&mut self, goals: [u16; 3]) -> Result<()> {
        self.arm.send_wrist(goals).await
    }
    async fn move_to(&mut self, target: &[u16], secs: f64) -> Result<()> {
        self.arm.move_to(target, secs).await
    }
    async fn read_wrist(&mut self) -> Result<[MotorState; 3]> {
        let mut out = [MotorState::default(); 3];
        for k in 0..3 {
            out[k] = self.arm.bus.read_state(WRIST[k] as u8 + 1).await?;
        }
        Ok(out)
    }
    async fn throw(&mut self, plan: &ThrowPlan, cfg: &ThrowConfig) -> Result<ThrowReport> {
        // Record camera frames while the arm moves (the camera is on the gripper and sees the ball leave).
        let t0 = Instant::now();
        let mut cam = Vec::new();
        let rep = {
            let rx = &mut self.cam.rx;
            let frames = &mut cam;
            let watch = async move {
                while rx.changed().await.is_ok() {
                    let d = *rx.borrow_and_update();
                    let t = d.t.checked_duration_since(t0).map_or(0.0, |x| x.as_secs_f64());
                    frames.push(crate::throw::CamSample { t, px: d.blob.map(|b| b.px), area: d.blob.map_or(0, |b| b.area) });
                }
                std::future::pending::<()>().await
            };
            tokio::select! {
                r = self.arm.throw_move(plan, cfg.abort_load, cfg.timeout_factor, cfg.record_after_s, cfg.torque_limit) => r,
                _ = watch => unreachable!(),
            }
        };
        let mut rep = rep?;
        rep.cam = cam;
        Ok(rep)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_run_may_start_at_rest_or_at_level() {
        let mut cfg = Config::example();
        let level = cfg.level().unwrap();
        let mut rest = level;
        rest[5] += 290; // like the real rest pose: M6 290 ticks from level
        cfg.poses.rest = Some(rest);
        assert!(check_start_pose(&level, &cfg).is_ok(), "at level");
        assert!(check_start_pose(&rest, &cfg).is_ok(), "at rest");
        let mut off = level;
        off[2] += 400;
        let e = check_start_pose(&off, &cfg).unwrap_err().to_string();
        assert!(e.contains("M3 is 400 ticks from level"), "{e}");
    }
}
