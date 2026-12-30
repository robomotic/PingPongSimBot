//! Lesson 3: the real controller on a simulated robot.
//!
//!     cargo run --example lesson3_balance_in_simulation
//!
//! This is the whole program in miniature. Three parts, the same three the robot uses:
//!
//! - the **body** (`SimPlant`): a simulated arm, ball and camera. Its servos react late, lag behind and have slop,
//!   as measured on the real arm. The real arm (`RealPlant`) offers the same interface, the `Plant` trait.
//! - the **brain** (`Balancer`): for each camera frame, decides the wrist goals. The code of lessons 1 and 2 is
//!   inside it (PD controller, pixel -> mm map), plus a filter and the wrist kinematics.
//! - the **loop** (`run_loop`): passes frames from the body to the brain and goals back, and writes a log.
//!
//! The program balances for 12 s with a weak brake (kd), then switches to the project's kd while running, the way
//! the Balance screen's live tuning does, and prints the ball's distance and speed for each half so you can compare.

use paddle_balance::balance::Balancer;
use paddle_balance::config::Config;
use paddle_balance::run::{run_loop, Cmd, Event};
use paddle_balance::sim::{SimParams, SimPlant};
use std::time::Duration;

const HALF_S: u64 = 12;

#[tokio::main(flavor = "current_thread")]
async fn main() -> anyhow::Result<()> {
    // The settings of the real arm (config/paddle.example.toml), with a weaker brake to start with.
    let mut cfg = Config::example();
    let project_control = cfg.control.clone();
    cfg.control.kd = 0.0008;
    cfg.poses.move_time_s = 1.0;

    let mut body = SimPlant::new(&cfg, SimParams::default(), 42)?;
    let brain = Balancer::new(cfg)?;

    // We talk to the running loop through a channel of commands, exactly like the full-screen app.
    let (commands, mut inbox) = tokio::sync::mpsc::unbounded_channel();
    commands.send(Cmd::PlaceBall)?;
    tokio::spawn(async move {
        tokio::time::sleep(Duration::from_secs(1 + HALF_S)).await;
        println!("--- switching kd 0.0008 -> {} (live) ---", project_control.kd);
        let _ = commands.send(Cmd::SetControl(project_control));
        tokio::time::sleep(Duration::from_secs(HALF_S)).await;
        let _ = commands.send(Cmd::Stop);
    });

    // The loop reports back through events. Print the status messages, and the ball once a second.
    let log_dir = std::path::PathBuf::from("paddle_logs"); // where the app's Results screen looks
    let mut frames = 0;
    // Ball distance and speed at every frame, for each kd (skipping the first 4 s after each change).
    let (mut weak, mut strong, mut since_change, mut last_kd) = (Vec::new(), Vec::new(), 0, 0.0);
    let summary = run_loop(&mut body, brain, &log_dir, &mut inbox, |event| match event {
        Event::Status(text) => println!("{text}"),
        Event::Frame(f) => {
            frames += 1;
            since_change = if f.control.kd == last_kd { since_change + 1 } else { 0 };
            last_kd = f.control.kd;
            if since_change > 4 * 29 {
                if last_kd < 0.001 { &mut weak } else { &mut strong }.push((f.tele.pos.norm(), f.tele.vel.norm()));
            }
            if frames % 29 == 0 {
                let t = &f.tele;
                println!(
                    "   ball {:5.1} mm from the centre, moving {:5.1} mm/s, blade tilted {:4.2} deg",
                    t.pos.norm(),
                    t.vel.norm(),
                    t.tilt.norm().to_degrees()
                );
            }
        }
        Event::Finished(_) => {}
    })
    .await?;

    let median = |mut v: Vec<f64>| {
        v.sort_by(|a, b| a.total_cmp(b));
        v.get(v.len() / 2).copied().unwrap_or(f64::NAN)
    };
    println!("\nlongest balance {:.1} s. Medians, after the first 4 s with each kd:", summary.longest_s);
    for (kd, frames) in [("0.0008", weak), ("0.002 ", strong)] {
        let (dist, speed): (Vec<f64>, Vec<f64>) = frames.into_iter().unzip();
        println!("   kd {kd}: ball {:.1} mm from the centre, moving {:.1} mm/s", median(dist), median(speed));
    }
    println!("every frame is in the log (open it in a spreadsheet, or in the app's Results screen):");
    println!("   {}", summary.log.display());
    println!("\nTry it: change kd, kp or SimParams (delay_frames, dead_zone_ticks) above and run again.");
    println!("Then open the app and do the same with the arrow keys: cargo run -- --sim");
    Ok(())
}
