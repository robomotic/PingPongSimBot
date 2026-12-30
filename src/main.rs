//! paddle-balance: keep an orange ball on a paddle held by the ElRobot follower.
//!
//!   paddle-balance --sim        the full-screen app on a simulated arm and ball: nothing moves, no hardware
//!   paddle-balance              the same app on the real arm (stop the NormaCore station first: Home screen, `x`)
//!   paddle-balance run [--sim]  balance without the app, one status line every 2 s
//!
//! This file only parses the command line. The code starts in `src/lib.rs`, which has the reading order.

#[cfg(target_os = "linux")]
use paddle_balance::{cli, tui};

use clap::{Parser, Subcommand};
use std::path::PathBuf;

#[derive(Parser)]
#[command(version, about)]
struct Cli {
    /// Config file (the app writes poses, calibrations and tuning into it).
    #[arg(short, long, default_value = "paddle.toml", global = true)]
    config: PathBuf,
    /// Simulated arm, ball and camera: nothing moves, no hardware needed.
    #[arg(long, global = true)]
    sim: bool,
    /// Where run logs are written (one CSV per run).
    #[arg(long, default_value = "paddle_logs", global = true)]
    log_dir: PathBuf,
    /// No command: open the full-screen app.
    #[command(subcommand)]
    cmd: Option<Cmd>,
}

#[derive(Subcommand)]
enum Cmd {
    /// Full-screen app (the default when no command is given).
    Tui,
    /// Ping M1-M8 and print their state (no motion).
    Scan {
        /// Store the present pose as the rest pose.
        #[arg(long)]
        save_rest: bool,
    },
    /// Run the ball detector and report fps / detections (no motion).
    VisionTest {
        #[arg(long, default_value_t = 10.0)]
        seconds: f64,
        /// Save the first frame as a PPM with the detection marked.
        #[arg(long)]
        snapshot: Option<PathBuf>,
    },
    /// Move M5, M6, M7 one at a time and check the model's joint signs against the ball's roll.
    ProbeJoints {
        #[arg(long, default_value_t = 35)]
        ticks: i32,
        /// Write the suggested sign changes to the config.
        #[arg(long)]
        apply: bool,
    },
    /// Balance without the app: rest -> level -> wait for ball -> balance. Ctrl-C returns to the start pose.
    Run,
}

#[cfg(target_os = "linux")]
#[tokio::main(flavor = "current_thread")]
async fn main() -> anyhow::Result<()> {
    let cli = Cli::parse();
    let cmd = cli.cmd.unwrap_or(Cmd::Tui);
    // Log lines would tear the full-screen app; keep the logger for the line-based commands only.
    if !matches!(cmd, Cmd::Tui) {
        env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();
    }
    match cmd {
        Cmd::Tui => tui::run(&cli.config, &cli.log_dir, cli.sim).await,
        Cmd::Scan { save_rest } => cli::scan(&cli.config, save_rest).await,
        Cmd::VisionTest { seconds, snapshot } => cli::vision_test(&cli.config, seconds, snapshot).await,
        Cmd::ProbeJoints { ticks, apply } => cli::probe_joints(&cli.config, ticks, apply).await,
        Cmd::Run => cli::run(&cli.config, &cli.log_dir, cli.sim).await,
    }
}

#[cfg(not(target_os = "linux"))]
fn main() {
    let _ = Cli::parse;
    eprintln!("paddle-balance needs Linux (V4L2 camera).");
    std::process::exit(1);
}
