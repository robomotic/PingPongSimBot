//! Lesson 1: a ball on a tilting plate, and why "P" is not enough.
//!
//!     cargo run --example lesson1_ball_and_tilt
//!
//! No robot, no camera, no library code: only the physics and the controller, in one dimension.
//!
//! Physics. Tilt the plate by an angle `theta` and the ball rolls downhill with acceleration
//!     a = 0.6 * g * theta          (hollow ball rolling without slipping; theta in rad, small)
//! So the only thing we control, the tilt, sets the ball's *acceleration*: not its position, not its speed.
//!
//! Controller. Each camera frame we look at the ball and choose a tilt:
//!     theta = -(kp * position + kd * velocity)
//! `kp` pushes the ball back toward the centre. `kd` brakes it. The four runs below show what each one does,
//! and what the robot's reaction time (about 150 ms from seeing to moving) does to them: a late brake first
//! overshoots, and a late brake that is too strong keeps the ball swinging for ever.

const G_MM_S2: f64 = 9810.0;
const BALL_ACCEL_PER_RAD: f64 = 0.6 * G_MM_S2; // mm/s^2 per rad of tilt
const FPS: f64 = 30.0; // camera frames per second
const MAX_TILT_RAD: f64 = 0.1745; // 10 degrees

/// Simulates 8 s, starting with the ball at rest 30 mm from the centre.
/// Returns the ball position (mm) at every frame.
fn simulate(kp: f64, kd: f64, delay_frames: usize) -> Vec<f64> {
    let dt = 1.0 / FPS;
    let (mut x, mut v) = (30.0, 0.0);
    // Tilts that were decided but have not reached the plate yet (the robot's reaction time).
    let mut on_the_way = std::collections::VecDeque::from(vec![0.0; delay_frames]);
    let mut trace = Vec::new();
    for _ in 0..(8.0 * FPS) as usize {
        // 1. The controller decides a tilt from what it sees now.
        let wanted = (-(kp * x + kd * v)).clamp(-MAX_TILT_RAD, MAX_TILT_RAD);
        // 2. The plate applies the tilt that was decided `delay_frames` ago.
        on_the_way.push_back(wanted);
        let theta = on_the_way.pop_front().unwrap();
        // 3. The ball rolls for one frame.
        v += BALL_ACCEL_PER_RAD * theta * dt;
        x += v * dt;
        trace.push(x);
    }
    trace
}

/// One text row per 1/3 s: the plate from -40 mm to +40 mm, `|` the centre, `o` the ball.
fn plot(trace: &[f64]) {
    for (i, x) in trace.iter().enumerate().step_by(10) {
        let mut row = [' '; 41];
        row[20] = '|';
        if x.abs() <= 40.0 {
            row[((x + 40.0) / 2.0).round() as usize] = 'o';
        }
        let note = if x.abs() > 40.0 { "  (off the plate)" } else { "" };
        println!("  {:4.1} s  [{}]{note}", i as f64 / FPS, row.iter().collect::<String>());
    }
}

fn main() {
    let runs = [
        ("1. P only: the ball is pushed back, but nothing brakes it", 0.0017, 0.0, 0),
        ("2. PD: the D term brakes the ball, so it settles", 0.0017, 0.0008, 0),
        ("3. The same PD, but the plate reacts 5 frames late (like the real arm): it overshoots first", 0.0017, 0.0008, 5),
        ("4. Late plate and a stronger brake: the brake now arrives at the wrong moment, the ball never settles", 0.0017, 0.002, 5),
    ];
    for (title, kp, kd, delay_frames) in runs {
        let trace = simulate(kp, kd, delay_frames);
        let last_2s = &trace[trace.len() - 2 * FPS as usize..];
        let swing = last_2s.iter().fold(0.0f64, |m, x| m.max(x.abs()));
        println!("\n{title}");
        println!("   kp = {kp} rad/mm, kd = {kd} rad/(mm/s), delay = {:.0} ms", delay_frames as f64 / FPS * 1e3);
        plot(&trace);
        println!("   furthest from the centre in the last 2 s: {swing:.1} mm");
    }
    println!("\nDelay limits how hard a controller may push. The real arm also has slop in its gears, and its blade");
    println!("moves the ball only about half as well as the formula says. Lesson 3 has all of that.");
    println!("\nTry it: change kp, kd and the delay in `runs` and run again.");
    println!("Next: cargo run --example lesson2_pixels_to_millimetres");
}
