//! `paddle.toml`: every setting, with defaults for the ElRobot follower and the v2 paddle.
//!
//! Nobody has to write this file by hand: the app's screens save their part of it (Pose: `poses`; Calibrate:
//! `camera.homography` and `camera.axes`; Camera: colour limits and exposure; Balance: `control`).
//! `config/paddle.example.toml` is a commented copy with the values of the real arm.
//!
//! Units used everywhere: **ticks** are servo position steps (4096 per turn, so 1 tick = 0.088°); lengths on the
//! blade are in mm from its centre; angles are in rad unless the name ends in `_deg`.

use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};
use std::path::Path;

/// Motor IDs 1..=8 map to index 0..=7. M8 (gripper) is only moved on the Pose screen, and at startup to hold the saved grip.
pub const N_MOTORS: usize = 8;
/// Wrist joints the controller moves (roll-pitch-roll).
pub const WRIST: [usize; 3] = [4, 5, 6]; // M5, M6, M7

/// One section of `paddle.toml` per field, in the order a session meets them.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Config {
    pub bus: BusConfig,
    pub poses: Poses,
    pub joints: Joints,
    pub camera: CameraConfig,
    pub control: ControlConfig,
    pub safety: Safety,
    pub system: SystemConfig,
    pub throw: ThrowConfig,
    pub figure: FigureConfig,
    pub flick: FlickConfig,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct BusConfig {
    /// Follower bus. A /dev/serial/by-id path survives reboots and USB re-plugs.
    pub port: String,
    pub timeout_ms: u64,
    /// Servo acceleration register for M5-M7 while balancing (0 = max). Lower is gentler on current.
    pub wrist_acc: u8,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct Poses {
    /// Rest pose ticks M1..M8 (Pose screen, `R`). A run only starts near rest or level.
    pub rest: Option<[u16; N_MOTORS]>,
    /// Level pose ticks M1..M8 (paddle blade horizontal). Taught on the Pose screen (`L`).
    pub level: Option<[u16; N_MOTORS]>,
    /// M8 (gripper) goal that squeezes the paddle firmly. Taught on the Pose screen (`G`).
    pub grip: Option<u16>,
    /// Seconds for rest -> level and level -> rest moves.
    pub move_time_s: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct Joints {
    /// rad = sign * (tick - zero) * 2pi/4096. The web viewer maps higher ticks to lower URDF angles, hence -1.
    pub sign: [f64; 7],
    pub zero: [f64; 7],
    /// Relative effort cost of M5, M6, M7 in the redundancy solver (higher = used less).
    pub wrist_weight: [f64; 3],
    /// Max excursion of M5-M7 from the level pose while balancing, ticks.
    pub wrist_range_ticks: [u16; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct CameraConfig {
    pub device: String,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    /// Manual exposure in 100 us units (40 = 4 ms, from RoboSim #69). None leaves auto exposure.
    pub exposure: Option<i64>,
    /// OpenCV-style HSV: H 0..179, S/V 0..255.
    pub hsv_low: [u8; 3],
    pub hsv_high: [u8; 3],
    /// Minimum blob area in half-resolution pixels.
    pub min_area: u32,
    /// Row-major 3x3 homography: full-res pixel -> blade mm. Set on the Calibrate screen.
    pub homography: Option<[f64; 9]>,
    /// Blob area (half-resolution pixels) of the ball lying at the blade centre. Set on the Calibrate screen
    /// with the camera map. With it, the ball's size gives its height above the blade (`estimator.rs`).
    pub ball_area_centre: Option<f64>,
    /// Only pixels that map inside this radius on the blade are searched.
    pub roi_radius_mm: f64,
    /// Ball-plane axes calibration (2x2, row-major): ball acceleration direction in blade mm
    /// for a unit tilt along the solver's (u, v) axes. Set on the Calibrate screen (`t`).
    pub axes: Option<[f64; 4]>,
    /// Use only the directions of the measured axes (unit length). The measured magnitudes vary with the
    /// servos' backlash and the ball's start, so they make a poor gain; kp/kd set the gain instead.
    pub axes_normalize: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct ControlConfig {
    /// Tilt (rad) per mm of ball offset.
    pub kp: f64,
    /// Tilt (rad) per mm/s of ball velocity.
    pub kd: f64,
    /// Tilt (rad) per mm*s of integrated offset.
    pub ki: f64,
    /// Largest tilt the integral term may ask for (rad).
    pub i_limit_rad: f64,
    /// Largest blade tilt the controller may ask for.
    pub max_tilt_deg: f64,
    /// Max change of commanded tilt per second.
    pub max_tilt_rate_deg_s: f64,
    /// No correction while the ball is inside this radius and slower than `deadband_speed_mm_s`.
    pub deadband_mm: f64,
    pub deadband_speed_mm_s: f64,
    /// Alpha-beta filter: how much of each new measurement goes into the position (`alpha`) and into the
    /// velocity (`beta`). 1 = trust the camera fully, small = smoother but slower.
    pub alpha: f64,
    pub beta: f64,
    /// Look-ahead to compensate camera + bus delay.
    pub predict_ms: f64,
    /// Goal changes smaller than this are not sent.
    pub min_goal_step_ticks: u16,
    /// Servo slop compensation for M5, M6, M7, in ticks: when a joint reverses direction, its goal is pushed this
    /// far past the target (half on each side of the dead zone) so the correction starts at once. 0 = off.
    pub backlash_ticks: [f64; 3],
    /// Null-space pull toward the level pose (fraction per tick).
    pub null_space_gain: f64,
    /// Damping of the pseudo-inverse near the M5/M7 singularity.
    pub damping: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct Safety {
    /// A run only starts if every joint is within this many ticks of the rest pose or of the level pose.
    pub start_tolerance_ticks: u16,
    /// Ball not seen for this long: back to level and wait for a ball.
    pub ball_lost_s: f64,
    /// Ball further than this from the centre: the same.
    pub edge_radius_mm: f64,
    /// How long the loop waits for one camera frame before it checks its commands again (s).
    pub no_frame_s: f64,
    /// Frames in a row with a ball before balancing starts.
    pub ball_confirm_frames: u32,
    /// A ball that looks higher than this above the blade (mm) is still in the hand: balancing does not start
    /// yet. Needs `camera.ball_area_centre`.
    pub held_above_mm: f64,
    /// Pose screen: how far each of M1..M7 may be moved from the level pose (ticks). Keeps manual moves near the
    /// known-safe working area above the table; widen deliberately if needed.
    pub pose_limit_ticks: [u16; 7],
    /// Gripper (M8) load at which the Pose screen backs the jaws off by itself (0..1000).
    pub grip_backoff_load: i16,
}

impl Default for BusConfig {
    fn default() -> Self {
        Self {
            port: "/dev/ttyACM1".into(),
            timeout_ms: 20,
            wrist_acc: 100,
        }
    }
}

impl Default for Poses {
    fn default() -> Self {
        Self {
            rest: None,
            level: None,
            grip: None,
            move_time_s: 3.0,
        }
    }
}

impl Default for Joints {
    fn default() -> Self {
        Self {
            sign: [-1.0; 7],
            zero: [2048.0; 7],
            wrist_weight: [3.0, 1.5, 1.0],
            wrist_range_ticks: [250, 250, 250],
        }
    }
}

impl Default for CameraConfig {
    fn default() -> Self {
        Self {
            device: "/dev/video0".into(),
            width: 640,
            height: 480,
            fps: 30,
            exposure: Some(40),
            hsv_low: [5, 100, 40],
            hsv_high: [25, 255, 255],
            min_area: 60,
            homography: None,
            ball_area_centre: None,
            roi_radius_mm: 80.0,
            axes: None,
            axes_normalize: true,
        }
    }
}

impl Default for ControlConfig {
    fn default() -> Self {
        // Hollow ball: a = 0.6 g theta. PD at ~0.5 Hz, zeta 0.7 gives kp ~ 1.7e-3 rad/mm, kd ~ 0.8e-3 rad/(mm/s).
        // The first real run (2026-11-19) showed ~150 ms servo lag and a 1 Hz limit cycle; a sim fitted to it
        // prefers kd ~ 2.0e-3 (median ball offset 22 mm -> ~9 mm).
        Self {
            kp: 0.0017,
            kd: 0.002,
            ki: 0.0,
            i_limit_rad: 0.03,
            max_tilt_deg: 10.0,
            max_tilt_rate_deg_s: 60.0,
            deadband_mm: 4.0,
            deadband_speed_mm_s: 10.0,
            alpha: 0.6,
            beta: 0.2,
            predict_ms: 60.0,
            min_goal_step_ticks: 2,
            backlash_ticks: [4.0, 16.0, 6.0],
            null_space_gain: 0.05,
            damping: 0.02,
        }
    }
}

impl Default for Safety {
    fn default() -> Self {
        Self {
            start_tolerance_ticks: 150,
            ball_lost_s: 0.5,
            edge_radius_mm: 65.0,
            no_frame_s: 0.2,
            ball_confirm_frames: 10,
            held_above_mm: 8.0,
            pose_limit_ticks: [150, 150, 150, 200, 400, 300, 400],
            grip_backoff_load: 600,
        }
    }
}

/// The Pi around the robot: the NormaCore station service and the wrist camera's USB identity.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct SystemConfig {
    /// systemd unit of the NormaCore station (owns the bus and the camera while it runs).
    pub station_service: String,
    /// USB vendor ID of the wrist camera (U20CAM: 0c45), for re-attaching it to the kernel.
    pub camera_usb_vendor: String,
}

impl Default for SystemConfig {
    fn default() -> Self {
        Self { station_service: "normacore-station".into(), camera_usb_vendor: "0c45".into() }
    }
}

/// "Throw back" (Balance screen `t`, Pose screen preview). See `throw.rs` and tools/throw_sim.py.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct ThrowConfig {
    /// End pose of M1..M7: blade about upright, face toward the camera side. Taught on the Pose screen with `T`.
    /// Default: the pose taught on 2026-11-20 (blade ~78 deg, simulated in MuJoCo).
    pub end: Option<[u16; 7]>,
    /// Fraction of full servo speed for a real throw. Below ~0.75 the ball hits the camera (simulation).
    pub speed: f64,
    /// Goal Speed register (steps/s) of the joint that moves furthest, at full speed. 3070 steps/s = 4.71 rad/s.
    pub max_speed_steps: u16,
    /// Acc register (unit 100 steps/s^2) of the joint that moves furthest, at full speed (1..254).
    pub acc: u8,
    /// Countdown after the key press (s).
    pub delay_s: f64,
    /// Where on the blade to throw from (mm along the handle axis; + = far edge, - = handle side). It sets the
    /// distance: in MuJoCo -50 mm throws furthest (~2.6 m), 0 ~1.7 m, +40 a short high lob (~0.6 m). During the
    /// countdown the balancer steers the ball there. Limited to ±`aim_limit_mm`.
    pub aim_y_mm: f64,
    /// Largest aim allowed (mm). Beyond ~25 mm the real balancer rarely holds the ball (2026-11-21 logs).
    pub aim_limit_mm: f64,
    /// Max blade tilt while steering the ball to the aim point (deg): keeps it from being flung off.
    pub aim_max_tilt_deg: f64,
    /// false (default): throw as soon as the countdown ends, wherever the ball is; the countdown still steers it toward
    /// the aim. true: wait (up to `settle_timeout_s`) until the ball is within `release_mm` of the aim and slow, else
    /// cancel.
    pub require_aim: bool,
    /// With `require_aim`: throw once the ball is within this radius of the aim point (mm) ...
    pub release_mm: f64,
    /// ... and slower than this (mm/s).
    pub settle_speed_mm_s: f64,
    /// Give up if the ball hasn't settled this long after the countdown (s).
    pub settle_timeout_s: f64,
    /// Time at the end pose before returning to level (s).
    pub hold_s: f64,
    /// Duration of the slow return to level (s).
    pub return_s: f64,
    /// Joints whose end goal is closer than this to the start (ticks) don't move (hand-teaching noise).
    pub min_joint_ticks: u16,
    /// How far each of M1..M7 may be from the level pose in the end pose (ticks). The throw is refused otherwise.
    pub limit_ticks: [u16; 7],
    /// Abort (hold where it is) if a moving joint's load stays above this (0..1000) for 3 reads in a row.
    pub abort_load: i16,
    /// Abort if the move hasn't finished after this many times the planned duration (+0.5 s).
    pub timeout_factor: f64,
    /// RAM Torque Limit (0..1000) of the moving joints during the throw; the old value is restored after.
    /// The follower's servos ship at 500 (EEPROM Max Torque 500 = 50 %), which halved the throw. 0 = leave as is.
    pub torque_limit: u16,
    /// Keep logging servos and camera this long after the move (part of `hold_s`), to see the ball leave (s).
    pub record_after_s: f64,
}

impl Default for ThrowConfig {
    fn default() -> Self {
        Self {
            end: Some([1999, 1015, 1763, 3131, 1880, 1237, 2220]),
            speed: 1.0,
            max_speed_steps: 3070,
            acc: 254,
            delay_s: 2.0,
            aim_y_mm: 0.0,
            aim_limit_mm: 25.0,
            aim_max_tilt_deg: 4.0,
            require_aim: false,
            release_mm: 8.0,
            settle_speed_mm_s: 60.0,
            settle_timeout_s: 4.0,
            hold_s: 0.6,
            return_s: 2.0,
            min_joint_ticks: 20,
            limit_ticks: [60, 60, 400, 300, 60, 800, 60],
            abort_load: 950,
            timeout_factor: 3.0,
            torque_limit: 1000,
            record_after_s: 0.4,
        }
    }
}

/// Rolling the ball along a figure (Balance screen `f`). See `figure.rs`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FigureConfig {
    /// Size of the figure: how far from the centre the target goes (mm). At most `figure::MAX_RADIUS_MM`.
    pub radius_mm: f64,
    /// Seconds for one lap. Shorter = faster, and the ball strays further from the line.
    pub period_s: f64,
    /// Max blade tilt while following a figure (deg): gentle, so the ball is not flung off.
    pub max_tilt_deg: f64,
}

impl Default for FigureConfig {
    fn default() -> Self {
        Self { radius_mm: 20.0, period_s: 8.0, max_tilt_deg: 4.0 }
    }
}

/// The flick test (Balance screen `k`, or a finger on the real arm). See `flick.rs`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FlickConfig {
    /// Simulation: how hard `k` kicks the ball (mm/s).
    pub speed_mm_s: f64,
    /// A ball faster than this has been flicked: the recovery clock starts (mm/s). Keep it above the speed of
    /// the ordinary wobble (about 45 mm/s on the real arm).
    pub detect_mm_s: f64,
    /// Recovered = within this distance of the target (mm) ...
    pub settle_mm: f64,
    /// ... and slower than this (mm/s), for half a second.
    pub settle_mm_s: f64,
}

impl Default for FlickConfig {
    fn default() -> Self {
        Self { speed_mm_s: 80.0, detect_mm_s: 70.0, settle_mm: 15.0, settle_mm_s: 50.0 }
    }
}

impl Config {
    pub fn load(path: &Path) -> Result<Self> {
        if !path.exists() {
            log::warn!("{} not found, using defaults", path.display());
            return Ok(Self::default());
        }
        let text = std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        toml::from_str(&text).with_context(|| format!("parsing {}", path.display()))
    }

    /// This config with whatever a simulation still needs (level pose, camera map, axes) filled in from
    /// [`Config::example`], so the simulator works with an empty or half-calibrated `paddle.toml`.
    pub fn for_simulation(&self) -> Self {
        let (mut cfg, ex) = (self.clone(), Self::example());
        if cfg.poses.level.is_none() {
            cfg.poses = ex.poses;
        }
        // The ball's size belongs to the camera map: take both from the same place.
        if cfg.camera.homography.is_none() {
            cfg.camera.ball_area_centre = ex.camera.ball_area_centre;
        }
        cfg.camera.homography = cfg.camera.homography.or(ex.camera.homography);
        cfg.camera.axes = cfg.camera.axes.or(ex.camera.axes);
        cfg
    }

    /// The calibrated config of the real NormaStation arm (config/paddle.example.toml), built in. Used by the
    /// simulator when the local config lacks a level pose or calibrations.
    pub fn example() -> Self {
        toml::from_str(include_str!("../config/paddle.example.toml")).expect("built-in example config parses")
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        let text = toml::to_string_pretty(self)?;
        std::fs::write(path, text).with_context(|| format!("writing {}", path.display()))?;
        log::info!("saved {}", path.display());
        Ok(())
    }

    pub fn tick_to_rad(&self, joint: usize, tick: f64) -> f64 {
        self.joints.sign[joint] * (tick - self.joints.zero[joint]) * std::f64::consts::TAU / 4096.0
    }

    pub fn rad_to_tick(&self, joint: usize, rad: f64) -> f64 {
        rad / (self.joints.sign[joint] * std::f64::consts::TAU / 4096.0) + self.joints.zero[joint]
    }

    pub fn level(&self) -> Result<[u16; N_MOTORS]> {
        self.poses
            .level
            .context("no level pose in the config: teach it on the Pose screen and save it with L")
    }
}
