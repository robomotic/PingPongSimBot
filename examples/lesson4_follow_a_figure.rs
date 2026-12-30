//! Lesson 4: roll the ball along a circle.
//!
//!     cargo run --example lesson4_follow_a_figure
//!
//! Until now the controller held the ball at one point, the centre. Nothing in it says the point has to stand
//! still. Here the point moves round a circle and the ball follows it.
//!
//! Two things are new, both in `Balancer::set_moving_target`:
//! - the push-back (kp) acts on the distance to the *moving* point, not to the centre;
//! - the brake (kd) acts on the ball's speed *relative to the point*. Without that, the brake would fight the
//!   very motion we are asking for.
//!
//! The program rolls a 20 mm circle slowly (one lap in 8 s), then fast (one lap in 4 s), and prints how far the
//! ball strays from the line each time. A moving target is harder than a still one: the controller is always a
//! little late (lesson 1), and the faster the target, the further "a little late" is.

use paddle_balance::balance::Balancer;
use paddle_balance::config::Config;
use paddle_balance::figure::Figure;
use paddle_balance::run::{run_loop, Cmd, Event};
use paddle_balance::sim::{SimParams, SimPlant};
use std::time::Duration;

const LAPS_S: [f64; 2] = [8.0, 4.0];
const EACH_S: u64 = 16;

#[tokio::main(flavor = "current_thread")]
async fn main() -> anyhow::Result<()> {
    let mut cfg = Config::example();
    cfg.poses.move_time_s = 1.0;
    cfg.figure.radius_mm = 20.0;
    cfg.figure.period_s = LAPS_S[0];
    let figure_cfg = cfg.figure.clone();

    let mut body = SimPlant::new(&cfg, SimParams::default(), 42)?;
    let brain = Balancer::new(cfg)?;

    let (commands, mut inbox) = tokio::sync::mpsc::unbounded_channel();
    commands.send(Cmd::PlaceBall)?;
    tokio::spawn(async move {
        tokio::time::sleep(Duration::from_secs(5)).await; // let the ball settle at the centre first
        let _ = commands.send(Cmd::SetFigure(Figure::Circle));
        tokio::time::sleep(Duration::from_secs(EACH_S)).await;
        println!("--- faster: one lap in {} s ---", LAPS_S[1]);
        let mut faster = figure_cfg;
        faster.period_s = LAPS_S[1];
        let _ = commands.send(Cmd::SetFigureConfig(faster));
        tokio::time::sleep(Duration::from_secs(EACH_S)).await;
        let _ = commands.send(Cmd::Stop);
    });

    // Distance between the ball and the moving point, at every frame, for each lap time.
    let mut off_line: [Vec<f64>; 2] = [Vec::new(), Vec::new()];
    let (mut frames, mut on_figure) = (0, 0);
    let log_dir = std::path::PathBuf::from("paddle_logs");
    let summary = run_loop(&mut body, brain, &log_dir, &mut inbox, |event| match event {
        Event::Status(text) => println!("{text}"),
        Event::Frame(f) if f.figure != Figure::Off => {
            frames += 1;
            on_figure += 1;
            let t = &f.tele;
            let which = if on_figure <= EACH_S as usize * 29 { 0 } else { 1 };
            // Skip the first 4 s of each part: the figure grows from the centre, and the speed has just changed.
            let since_change = on_figure - which * EACH_S as usize * 29;
            if since_change > 4 * 29 {
                off_line[which].push((t.pos - t.target).norm());
            }
            if frames % 58 == 0 {
                println!(
                    "   point at ({:+5.1}, {:+5.1}) mm, ball at ({:+5.1}, {:+5.1}) mm: {:4.1} mm apart",
                    t.target.x, t.target.y, t.pos.x, t.pos.y, (t.pos - t.target).norm()
                );
            }
        }
        _ => {}
    })
    .await?;

    println!("\nlongest balance {:.1} s. Median distance of the ball from the moving point:", summary.longest_s);
    for (lap, mut d) in LAPS_S.iter().zip(off_line) {
        d.sort_by(|a, b| a.total_cmp(b));
        match d.get(d.len() / 2) {
            Some(m) => println!("   one lap in {lap} s: {m:.1} mm"),
            None => println!("   one lap in {lap} s: the ball was lost"),
        }
    }
    println!("\nTry it: Figure::Eight, a bigger radius_mm, a shorter lap. When does the ball fall off?");
    println!("In the app: cargo run -- --sim, start, b, then f.");
    Ok(())
}
