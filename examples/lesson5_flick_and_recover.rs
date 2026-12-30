//! Lesson 5: flick the ball and time the recovery.
//!
//!     cargo run --example lesson5_flick_and_recover
//!
//! "Is this controller good?" needs a number. One classic test: disturb the system the same way every time and
//! measure how long it takes to come back. Here the simulated ball gets a kick of 80 mm/s, and the clock runs
//! until the ball has been close to the centre and slow for half a second (`flick.rs`).
//!
//! The program does this with three values of the brake, kd. Remember lesson 1: too little brake and the ball
//! swings; with a late reaction, too much brake is not good either.
//!
//! On the real arm the same clock starts by itself when you flick the ball with a finger.

use paddle_balance::balance::Balancer;
use paddle_balance::config::Config;
use paddle_balance::run::{run_loop, Cmd, Event};
use paddle_balance::sim::{SimParams, SimPlant};
use std::time::Duration;

const KDS: [f64; 3] = [0.0006, 0.0012, 0.002];

#[tokio::main(flavor = "current_thread")]
async fn main() -> anyhow::Result<()> {
    let mut cfg = Config::example();
    cfg.poses.move_time_s = 1.0;
    cfg.control.kd = KDS[0];
    let control = cfg.control.clone();

    let mut body = SimPlant::new(&cfg, SimParams::default(), 42)?;
    let brain = Balancer::new(cfg)?;

    let (commands, mut inbox) = tokio::sync::mpsc::unbounded_channel();
    commands.send(Cmd::PlaceBall)?;
    tokio::spawn(async move {
        for kd in KDS {
            let mut c = control.clone();
            c.kd = kd;
            let _ = commands.send(Cmd::SetControl(c));
            tokio::time::sleep(Duration::from_secs(5)).await; // settle with this kd
            println!("--- kd = {kd}: kick ---");
            let _ = commands.send(Cmd::Kick);
            tokio::time::sleep(Duration::from_secs(7)).await; // time to recover
        }
        let _ = commands.send(Cmd::Stop);
    });

    // The loop reports each finished recovery in the frames that follow it; note the kd that was active.
    let mut results: Vec<(f64, f64, f64)> = Vec::new();
    let mut seen = None;
    let log_dir = std::path::PathBuf::from("paddle_logs");
    run_loop(&mut body, brain, &log_dir, &mut inbox, |event| match event {
        Event::Status(text) if text != "gains updated" => println!("{text}"),
        Event::Frame(f) if f.recovery != seen => {
            seen = f.recovery;
            if let Some(r) = f.recovery {
                results.push((f.control.kd, r.time_s, r.peak_mm));
            }
        }
        _ => {}
    })
    .await?;

    println!("\n    kd      back after   furthest from the centre");
    for (kd, time_s, peak_mm) in &results {
        println!("  {kd:<7}   {time_s:>5.1} s      {peak_mm:>5.0} mm");
    }
    if results.len() < KDS.len() {
        println!("  (a kd is missing: the ball fell off, or did not settle in time)");
    }
    println!("\nOne kick is one sample: run it again and the numbers move a little. Try other kd, kp, and a harder");
    println!("kick (cfg.flick.speed_mm_s). In the app: cargo run -- --sim, start, b, then k.");
    Ok(())
}
