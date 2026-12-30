//! The few line-based commands, for scripts and SSH sessions without a full-screen terminal:
//! `scan` and `vision-test` (read-only checks), `probe-joints` (joint-sign check) and `run` (balance without the
//! app). Everything else (poses, gripper, calibration, tuning) is in the full-screen app, `tui/`.

use crate::bus::Bus;
use crate::config::{Config, N_MOTORS, WRIST};
use crate::control::{fit_acceleration, BALL_ACCEL_PER_RAD};
use crate::estimator::Homography;
use crate::kinematics::WristModel;
use crate::vision::{self, capture, Detection};
use anyhow::{bail, Context, Result};
use nalgebra::Vector2;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};
use tokio::io::{AsyncBufReadExt, BufReader};

use crate::arm::{joint_rad, Arm};

async fn prompt(msg: &str) -> Result<String> {
    print!("{msg}");
    std::io::stdout().flush()?;
    let mut line = String::new();
    BufReader::new(tokio::io::stdin()).read_line(&mut line).await?;
    Ok(line.trim().to_string())
}

fn homography(cfg: &Config) -> Result<Homography> {
    cfg.camera
        .homography
        .map(|h| Homography::from_row_major(&h))
        .context("no camera map in the config: do it on the Calibrate screen first")
}

/// Wait for the next camera detection, or None after `timeout`.
async fn next_det(rx: &mut tokio::sync::watch::Receiver<Detection>, timeout: Duration) -> Result<Option<Detection>> {
    match tokio::time::timeout(timeout, rx.changed()).await {
        Ok(Ok(())) => Ok(Some(*rx.borrow_and_update())),
        Ok(Err(_)) => bail!("camera thread stopped"),
        Err(_) => Ok(None),
    }
}

// ---------------------------------------------------------------------------------------------------------------

pub async fn scan(cfg_path: &Path, save_rest: bool) -> Result<()> {
    let mut cfg = Config::load(cfg_path)?;
    let mut bus = Bus::open(&cfg.bus.port, cfg.bus.timeout_ms)?;
    println!("port {}", cfg.bus.port);
    println!(" id  ping  pos   speed  load  volt  temp  curr_mA  torque");
    let mut pos = [0u16; N_MOTORS];
    for id in 1..=8u8 {
        if !bus.ping(id).await {
            println!(" {id:>2}  --");
            continue;
        }
        let s = bus.read_state(id).await?;
        let tq = bus.read_torque_enabled(id).await.unwrap_or(false);
        pos[id as usize - 1] = s.position;
        println!(
            " {id:>2}  ok   {:>4}  {:>5}  {:>4}  {:>4.1}  {:>4}  {:>7.0}  {}",
            s.position,
            s.speed,
            s.load,
            s.voltage_dv as f64 / 10.0,
            s.temperature_c,
            s.current_ma,
            if tq { "on" } else { "OFF" }
        );
    }
    println!("rest = {:?}", pos);
    if let Some(level) = cfg.poses.level {
        println!("level = {:?}", level);
    }
    if save_rest {
        cfg.poses.rest = Some(pos);
        cfg.save(cfg_path)?;
    }
    Ok(())
}

pub async fn vision_test(cfg_path: &Path, seconds: f64, snapshot: Option<PathBuf>) -> Result<()> {
    let cfg = Config::load(cfg_path)?;
    let h = cfg.camera.homography.map(|h| Homography::from_row_major(&h));
    let (stx, srx) = std::sync::mpsc::channel();
    let mut cam = capture::start(&cfg.camera, h, snapshot.as_ref().map(|_| stx))?;
    let t0 = Instant::now();
    let (mut frames, mut found, mut last_print, mut max_ms) = (0u32, 0u32, Instant::now(), 0f64);
    let mut snap_frame: Option<Vec<u8>> = None;
    while t0.elapsed().as_secs_f64() < seconds {
        let Some(d) = next_det(&mut cam.rx, Duration::from_secs(1)).await? else {
            println!("no frame for 1 s");
            continue;
        };
        frames += 1;
        max_ms = max_ms.max(d.detect_ms);
        if snap_frame.is_none() {
            snap_frame = srx.try_recv().ok();
            if let (Some(f), Some(path)) = (&snap_frame, &snapshot) {
                vision::save_ppm(path, f, cfg.camera.width as usize, cfg.camera.height as usize, d.blob.map(|b| b.px))?;
                println!("saved {}", path.display());
            }
        }
        if let Some(b) = d.blob {
            found += 1;
            if last_print.elapsed() > Duration::from_millis(500) {
                last_print = Instant::now();
                let mm = h.map(|h| h.apply(b.px));
                println!(
                    "ball px ({:.0},{:.0}) area {} blobs {} hsv ({:.0},{:.0},{:.0}) {} detect {:.1} ms",
                    b.px.x,
                    b.px.y,
                    b.area,
                    d.n_blobs,
                    b.hsv[0],
                    b.hsv[1],
                    b.hsv[2],
                    mm.map(|m| format!("blade ({:.1},{:.1}) mm", m.x, m.y)).unwrap_or_default(),
                    d.detect_ms
                );
            }
        } else if last_print.elapsed() > Duration::from_millis(500) {
            last_print = Instant::now();
            println!("no ball (blobs {})", d.n_blobs);
        }
    }
    let el = t0.elapsed().as_secs_f64();
    println!("{frames} frames in {el:.1} s = {:.1} fps, ball found {:.0}%, detect max {max_ms:.1} ms", frames as f64 / el, 100.0 * found as f64 / frames.max(1) as f64);
    Ok(())
}

/// Move M5, M6, M7 one at a time by `ticks` and measure which way the ball rolls, then compare with the model.
/// Pairwise angles between the joints' effects do not depend on how the camera axes are oriented, so a joint whose
/// sign is wrong in the model shows up as an angle near 180 - expected.
pub async fn probe_joints(cfg_path: &Path, ticks: i32, apply: bool) -> Result<()> {
    let mut cfg = Config::load(cfg_path)?;
    let level = cfg.level()?;
    let h = homography(&cfg)?;
    let (mut arm, _) = Arm::open(&cfg).await?;
    arm.move_to(&level, cfg.poses.move_time_s).await?;
    let mut cam = capture::start(&cfg.camera, Some(h), None)?;

    let q = joint_rad(&cfg, &level);
    let model = WristModel::new(&q, cfg.joints.wrist_weight, cfg.control.damping);
    let jac = model.jacobian(&[q[4], q[5], q[6]]);
    let rad_per_tick = std::f64::consts::TAU / 4096.0;

    let mut measured = [Vector2::zeros(); 3];
    for k in 0..3 {
        let j = WRIST[k];
        loop {
            prompt(&format!("M{}: put the ball at the blade centre, let go, press Enter... ", j + 1)).await?;
            let base = record_mm(&mut cam.rx, &h, 0.3).await?;
            let a0 = fit_acceleration(&base).unwrap_or_else(Vector2::zeros);
            let mut g = level;
            g[j] = (g[j] as i32 + ticks).clamp(0, 4095) as u16;
            arm.send(g[..7].try_into().unwrap()).await?;
            let samples = record_mm(&mut cam.rx, &h, 0.45).await?;
            arm.move_to(&level, 0.5).await?;
            let late: Vec<_> = samples.iter().copied().filter(|(t, _)| *t >= 0.15).collect();
            match fit_acceleration(&late) {
                Some(a) if late.len() >= 6 => {
                    measured[k] = (a - a0) / ticks as f64; // mm/s^2 per tick
                    let model_mag = BALL_ACCEL_PER_RAD * jac.column(k).norm() * rad_per_tick;
                    println!(
                        "  M{}: ball accel {:.1} mm/s^2 per tick, direction {:.0} deg, {:.2} of the model",
                        j + 1,
                        measured[k].norm(),
                        measured[k].y.atan2(measured[k].x).to_degrees(),
                        measured[k].norm() / model_mag
                    );
                    break;
                }
                _ => println!("  ball not tracked well enough ({} frames); again", late.len()),
            }
        }
    }
    arm.move_to(&level, 0.5).await?;

    let angle = |a: Vector2<f64>, b: Vector2<f64>| (a.dot(&b) / (a.norm() * b.norm())).clamp(-1.0, 1.0).acos().to_degrees();
    // Model effect per tick of each joint in the (u, v) tilt plane, with the configured signs.
    let model_col = |k: usize, flip: f64| -> Vector2<f64> {
        let c = jac.column(k);
        Vector2::new(c[0], c[1]) * cfg.joints.sign[WRIST[k]] * flip
    };
    println!("\n  pair     model   measured");
    for (a, b) in [(0, 1), (0, 2), (1, 2)] {
        println!(
            "  M{}-M{}   {:>5.0}   {:>5.0}",
            WRIST[a] + 1,
            WRIST[b] + 1,
            angle(model_col(a, 1.0), model_col(b, 1.0)),
            angle(measured[a], measured[b])
        );
    }
    // Which sign flips (M6 as reference) make the model agree with the measurement best?
    let mut best = (f64::MAX, [1.0, 1.0, 1.0]);
    for f5 in [1.0, -1.0] {
        for f7 in [1.0, -1.0] {
            let f = [f5, 1.0, f7];
            let err: f64 = [(0, 1), (0, 2), (1, 2)]
                .iter()
                .map(|&(a, b)| (angle(model_col(a, f[a]), model_col(b, f[b])) - angle(measured[a], measured[b])).powi(2))
                .sum();
            if err < best.0 {
                best = (err, f);
            }
        }
    }
    let flips: Vec<String> = (0..3).filter(|&k| best.1[k] < 0.0).map(|k| format!("M{}", WRIST[k] + 1)).collect();
    if flips.is_empty() {
        println!("\n  signs agree with the measurement (rms angle error {:.0} deg)", (best.0 / 3.0).sqrt());
    } else {
        println!(
            "\n  best fit: flip the sign of {} (rms angle error {:.0} deg)",
            flips.join(", "),
            (best.0 / 3.0).sqrt()
        );
        if apply {
            for k in 0..3 {
                cfg.joints.sign[WRIST[k]] *= best.1[k];
            }
            cfg.camera.axes = None; // the axes map depends on the signs
            cfg.save(cfg_path)?;
            println!("  applied; joints.sign = {:?}. Redo the axes on the Calibrate screen (t).", cfg.joints.sign);
        } else {
            println!("  re-run with --apply to change joints.sign, then redo the axes on the Calibrate screen (t)");
        }
    }
    Ok(())
}

/// Ball positions in blade mm over `secs`, time measured from the call.
async fn record_mm(
    rx: &mut tokio::sync::watch::Receiver<Detection>,
    h: &Homography,
    secs: f64,
) -> Result<Vec<(f64, Vector2<f64>)>> {
    let t0 = Instant::now();
    let mut out = Vec::new();
    while t0.elapsed().as_secs_f64() < secs {
        if let Some(Detection { blob: Some(b), t, .. }) = next_det(rx, Duration::from_millis(100)).await? {
            out.push((t.saturating_duration_since(t0).as_secs_f64(), h.apply(b.px)));
        }
    }
    Ok(out)
}

// ---------------------------------------------------------------------------------------------------------------

/// Balance without the full-screen app: one status line every 2 s. With `sim`, on the simulated arm and ball.
pub async fn run(cfg_path: &Path, log_dir: &Path, sim: bool) -> Result<()> {
    use crate::balance::Balancer;
    use crate::plant::RealPlant;
    use crate::run::{run_loop, Cmd, Event};
    use crate::sim::{SimParams, SimPlant};
    let cfg = Config::load(cfg_path)?;
    let cfg = if sim { cfg.for_simulation() } else { cfg };
    let bal = Balancer::new(cfg.clone())?;
    let (tx, mut rx) = tokio::sync::mpsc::unbounded_channel();
    if sim {
        // Nobody is there to put the ball on the paddle: do it once the blade is level.
        let _ = tx.send(Cmd::PlaceBall);
    }
    tokio::spawn(async move {
        if tokio::signal::ctrl_c().await.is_ok() {
            let _ = tx.send(Cmd::Stop);
        }
    });
    println!("Ctrl-C stops and returns to the start pose.");
    let mut last_status = Instant::now();
    let emit = |ev| match ev {
        Event::Status(s) => println!("{s}"),
        Event::Frame(f) if last_status.elapsed() > Duration::from_secs(2) => {
            last_status = Instant::now();
            let t = &f.tele;
            println!(
                "{:?}: ball ({:.0}, {:.0}) mm  tilt ({:.1}, {:.1}) deg  wrist mA ({:.0}, {:.0}, {:.0})  latency {:.0} ms",
                t.phase, t.pos.x, t.pos.y, t.tilt.x.to_degrees(), t.tilt.y.to_degrees(),
                f.current[0], f.current[1], f.current[2], f.latency_ms
            );
        }
        _ => {}
    };
    let summary = if sim {
        run_loop(&mut SimPlant::new(&cfg, SimParams::default(), 1)?, bal, log_dir, &mut rx, emit).await?
    } else {
        run_loop(&mut RealPlant::open(&cfg).await?, bal, log_dir, &mut rx, emit).await?
    };
    if let Some(e) = &summary.error {
        eprintln!("stopped: {e}");
    }
    println!(
        "longest balance {:.1} s; mean wrist current M5 {:.0} mA, M6 {:.0} mA, M7 {:.0} mA; log {}",
        summary.longest_s,
        summary.mean_current_ma[0],
        summary.mean_current_ma[1],
        summary.mean_current_ma[2],
        summary.log.display()
    );
    Ok(())
}
