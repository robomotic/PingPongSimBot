//! The **loop** that joins the brain ([`Balancer`]) to the body ([`Plant`]).
//!
//! [`run_loop`] is one whole session: move to level, then for every camera frame ask the balancer what to do and
//! send it to the plant, until [`Cmd::Stop`] or an error; then return to the start pose. Each frame is written to
//! a CSV ([`RunLog`]) and reported as an [`Event`], which is all the full-screen app and the `run` command see.

use crate::arm::wrist_of;
use crate::balance::{Action, Balancer, Phase, Telemetry};
use crate::bus::MotorState;
use crate::config::{ControlConfig, FigureConfig};
use crate::figure::{self, Figure};
use crate::flick::{FlickTimer, Recovery};
use crate::plant::Plant;
use crate::throw::ThrowPlan;
use anyhow::{bail, Result};
use nalgebra::Vector2;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

// ---------------------------------------------------------------------------------------------------------------
// Run log (CSV). The active gains are on every row, so live tuning is visible in the analysis.

/// `tx,ty` is the point the ball is held at (the centre, a throw aim or a point on a figure); `h` is the ball's
/// estimated height above the blade (mm, empty if not calibrated).
pub const LOG_HEADER: &str = "t,state,seq,found,px,py,area,blobs,bx,by,vx,vy,tilt_x,tilt_y,u,v,g5,g6,g7,p5,p6,p7,i5,i6,i7,latency_ms,detect_ms,kp,kd,bl5,bl6,bl7,deadband_mm,ki,tx,ty,h";

pub struct RunLog {
    pub path: PathBuf,
    w: std::io::BufWriter<std::fs::File>,
    t0: Instant,
}

impl RunLog {
    pub fn create(dir: &Path, prefix: &str) -> Result<Self> {
        std::fs::create_dir_all(dir)?;
        let stamp = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH)?.as_secs();
        let path = dir.join(format!("{prefix}_{stamp}.csv"));
        let mut w = std::io::BufWriter::new(std::fs::File::create(&path)?);
        writeln!(w, "{LOG_HEADER}")?;
        Ok(Self { path, w, t0: Instant::now() })
    }

    pub fn write(&mut self, s: &Snapshot) -> Result<()> {
        let t = &s.tele;
        let px = t.ball_px.unwrap_or_else(Vector2::zeros);
        let b = t.ball.unwrap_or_else(Vector2::zeros);
        let c = &s.control;
        writeln!(
            self.w,
            "{:.4},{:?},{},{},{:.1},{:.1},{},{},{:.2},{:.2},{:.1},{:.1},{:.5},{:.5},{:.5},{:.5},{},{},{},{},{},{},{:.0},{:.0},{:.0},{:.1},{:.1},{},{},{},{},{},{},{},{:.1},{:.1},{}",
            t.t.saturating_duration_since(self.t0).as_secs_f64(),
            t.phase, t.seq, t.ball.is_some() as u8, px.x, px.y, t.area, t.n_blobs,
            b.x, b.y, t.vel.x, t.vel.y, t.tilt.x, t.tilt.y, t.uv.x, t.uv.y,
            s.goal[0], s.goal[1], s.goal[2], s.present[0], s.present[1], s.present[2],
            s.current[0], s.current[1], s.current[2], s.latency_ms, t.detect_ms,
            c.kp, c.kd, c.backlash_ticks[0], c.backlash_ticks[1], c.backlash_ticks[2], c.deadband_mm, c.ki,
            t.target.x, t.target.y, t.height_mm.map_or(String::new(), |h| format!("{h:.1}"))
        )?;
        Ok(())
    }

    pub fn flush(&mut self) -> Result<()> {
        self.w.flush()?;
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Run loop.

/// Commands into a running loop (from the TUI, or Ctrl-C in the CLI).
#[derive(Debug, Clone)]
pub enum Cmd {
    SetControl(ControlConfig),
    Pause(bool),
    PlaceBall,
    /// Start the throw countdown (the ball must be balancing).
    Throw,
    CancelThrow,
    /// Throw aim along the handle axis (mm), see `throw.aim_y_mm`.
    SetAim(f64),
    /// Roll the ball along a figure, or back to the centre with [`Figure::Off`].
    SetFigure(Figure),
    /// Flick test. Simulation: push the ball. Real arm: nothing moves; flick the ball with a finger.
    /// Either way the recovery is timed by itself (see `flick.rs`).
    Kick,
    /// New size / speed of the figure, applied live.
    SetFigureConfig(FigureConfig),
    Stop,
}

/// One frame of everything the UI and the log need.
#[derive(Debug, Clone)]
pub struct Snapshot {
    pub tele: Telemetry,
    pub goal: [u16; 3],
    pub present: [u16; 3],
    pub current: [f64; 3],
    pub latency_ms: f64,
    pub control: ControlConfig,
    /// Throw countdown: seconds left (0 = waiting for the ball to settle). None = no throw pending.
    pub throw_in: Option<f64>,
    /// The figure the ball is following right now.
    pub figure: Figure,
    /// A flick is being timed right now.
    pub recovering: bool,
    /// Result of the last flick, if any.
    pub recovery: Option<Recovery>,
}

#[derive(Debug, Clone)]
pub struct Summary {
    pub longest_s: f64,
    pub duration_s: f64,
    pub mean_current_ma: [f64; 3],
    pub log: PathBuf,
    pub error: Option<String>,
}

#[derive(Debug, Clone)]
pub enum Event {
    Status(String),
    Frame(Box<Snapshot>),
    Finished(Summary),
}

/// Move to level, balance until [`Cmd::Stop`] or an error, then return to the start pose.
/// Every frame is logged and reported through `emit`.
pub async fn run_loop<P: Plant>(
    plant: &mut P,
    mut bal: Balancer,
    log_dir: &Path,
    cmds: &mut tokio::sync::mpsc::UnboundedReceiver<Cmd>,
    mut emit: impl FnMut(Event),
) -> Result<Summary> {
    let level = bal.cfg.level()?;
    let mut log = RunLog::create(log_dir, if plant.kind() == "sim" { "sim" } else { "run" })?;
    emit(Event::Status(format!("moving to level ({:.0} s)...", bal.cfg.poses.move_time_s)));
    plant.move_to(&level, bal.cfg.poses.move_time_s).await?;
    emit(Event::Status("level: put the ball on the paddle".into()));

    let t0 = Instant::now();
    let mut charge = [0f64; 3];
    let mut last_frame = Instant::now();
    let mut bus_errors = 0;
    let mut no_frame_since: Option<Instant> = None;
    let mut wrist_state = [MotorState::default(); 3];
    let no_frame = Duration::from_secs_f64(bal.cfg.safety.no_frame_s);
    // Throw countdown: (when the countdown ends, the plan).
    let mut throw_at: Option<(Instant, ThrowPlan)> = None;
    let mut throws = 0u32;
    // Figure: which one, how many laps done (so a new period does not make the target jump), and a 0..1 ramp that
    // grows the figure from the centre over 2 s instead of jumping onto it.
    let mut fig = Figure::Off;
    let (mut fig_turns, mut fig_ramp) = (0.0f64, 0.0f64);
    let mut flick = FlickTimer::default();
    let mut last_recovery: Option<Recovery> = None;

    let result: Result<()> = async {
        loop {
            let det = tokio::select! {
                c = cmds.recv() => {
                    match c {
                        None | Some(Cmd::Stop) => return Ok(()),
                        Some(Cmd::SetControl(c)) => { bal.set_control(c); emit(Event::Status("gains updated".into())); }
                        Some(Cmd::Pause(p)) => { bal.set_paused(p); emit(Event::Status(if p { "paused: holding level".into() } else { "resumed: put the ball on the paddle".into() })); }
                        Some(Cmd::PlaceBall) => plant.place_ball(),
                        Some(Cmd::SetFigure(f)) => {
                            if f != Figure::Off && bal.phase() != Phase::Balance {
                                emit(Event::Status("figure: put the ball on the paddle first".into()));
                            } else if f != Figure::Off && throw_at.is_some() {
                                emit(Event::Status("figure: a throw is pending".into()));
                            } else {
                                fig = f;
                                (fig_turns, fig_ramp) = (0.0, 0.0);
                                if f == Figure::Off {
                                    bal.set_target(Vector2::zeros());
                                }
                                emit(Event::Status(match f {
                                    Figure::Off => "figure off: back to the centre".into(),
                                    _ => format!("rolling a {}: {:.0} mm, one lap in {:.0} s", f.name(), bal.cfg.figure.radius_mm, bal.cfg.figure.period_s),
                                }));
                            }
                        }
                        Some(Cmd::SetFigureConfig(c)) => bal.cfg.figure = c,
                        Some(Cmd::Kick) => {
                            if bal.phase() != Phase::Balance {
                                emit(Event::Status("flick: put the ball on the paddle first".into()));
                            } else if plant.kind() == "sim" {
                                // A direction that differs from kick to kick, without a random-number crate.
                                let a = t0.elapsed().as_secs_f64() * 7.3;
                                plant.kick_ball(Vector2::new(a.cos(), a.sin()) * bal.cfg.flick.speed_mm_s);
                                flick.start(t0.elapsed().as_secs_f64(), 0.0);
                                emit(Event::Status(format!("flick: kicked the ball at {:.0} mm/s", bal.cfg.flick.speed_mm_s)));
                            } else {
                                emit(Event::Status("flick the ball with a finger: the recovery is timed by itself".into()));
                            }
                        }
                        Some(Cmd::Throw) => {
                            if bal.phase() != Phase::Balance {
                                emit(Event::Status("throw: put the ball on the paddle first".into()));
                            } else {
                                match crate::throw::plan(&bal.cfg, &level, bal.cfg.throw.speed) {
                                    Ok(p) => {
                                        fig = Figure::Off;
                                        let lim = bal.cfg.throw.aim_limit_mm.abs();
                                        let aim = bal.cfg.throw.aim_y_mm.clamp(-lim, lim);
                                        bal.set_target(Vector2::new(0.0, aim));
                                        emit(Event::Status(format!(
                                            "THROW in {:.0} s at {:.0} % speed ({:.2} s move), aim {aim:+.0} mm: any key cancels",
                                            bal.cfg.throw.delay_s, p.speed_frac * 100.0, p.duration_s
                                        )));
                                        throw_at = Some((Instant::now() + Duration::from_secs_f64(bal.cfg.throw.delay_s), p));
                                    }
                                    Err(e) => emit(Event::Status(format!("throw refused: {e:#}"))),
                                }
                            }
                        }
                        Some(Cmd::CancelThrow) => {
                            bal.set_target(Vector2::zeros());
                            if throw_at.take().is_some() {
                                emit(Event::Status("throw cancelled".into()));
                            }
                        }
                        Some(Cmd::SetAim(a)) => {
                            let lim = bal.cfg.throw.aim_limit_mm.abs();
                            bal.cfg.throw.aim_y_mm = a.clamp(-lim, lim);
                            if throw_at.is_some() {
                                bal.set_target(Vector2::new(0.0, bal.cfg.throw.aim_y_mm));
                            }
                        }
                    }
                    continue;
                }
                d = plant.next_frame(no_frame) => d?,
            };
            let Some(det) = det else {
                let since = *no_frame_since.get_or_insert_with(Instant::now);
                if since.elapsed() > Duration::from_secs(1) {
                    bail!("camera delivered no frame for 1 s");
                }
                continue;
            };
            no_frame_since = None;
            let dt = last_frame.elapsed().as_secs_f64();
            last_frame = Instant::now();

            // Figure: move the target along it. A lost ball ends the figure.
            if fig != Figure::Off {
                if bal.phase() != Phase::Balance {
                    fig = Figure::Off;
                    bal.set_target(Vector2::zeros());
                } else {
                    let fc = bal.cfg.figure.clone();
                    fig_ramp = (fig_ramp + dt / 2.0).min(1.0);
                    fig_turns += dt / fc.period_s.max(0.1);
                    let r = fc.radius_mm.clamp(0.0, figure::MAX_RADIUS_MM) * fig_ramp;
                    let (pos, vel) = figure::point(fig, r, fc.period_s, fig_turns);
                    bal.set_moving_target(pos, vel, fc.max_tilt_deg.to_radians());
                }
            }
            let (action, tele) = bal.on_frame(&det, wrist_of(&plant.cmd()));
            // Throw: after the countdown, go as soon as the ball is near the centre and slow.
            let mut throw_now = None;
            let mut throw_in = None;
            let mut throw_note = String::new();
            if let Some((at, _)) = &throw_at {
                let tc = bal.cfg.throw.clone();
                let now = Instant::now();
                if tele.phase != Phase::Balance || matches!(action, Action::ReturnToLevel(_)) {
                    throw_at = None;
                    bal.set_target(Vector2::zeros());
                    emit(Event::Status("throw cancelled: the ball left the paddle".into()));
                } else if now < *at {
                    throw_in = Some((*at - now).as_secs_f64());
                } else if !tc.require_aim
                    || ((tele.pos - bal.target()).norm() <= tc.release_mm && tele.vel.norm() <= tc.settle_speed_mm_s)
                {
                    // Default: throw when the countdown ends, wherever the ball is (it was steered toward the aim
                    // during the countdown). With throw.require_aim, wait for it to settle on the aim first.
                    throw_note = format!(
                        " (ball {:.0} mm from the aim, {:.0} mm/s)",
                        (tele.pos - bal.target()).norm(),
                        tele.vel.norm()
                    );
                    throw_now = throw_at.take().map(|(_, p)| p);
                } else if (now - *at).as_secs_f64() > tc.settle_timeout_s {
                    throw_at = None;
                    bal.set_target(Vector2::zeros());
                    emit(Event::Status(format!(
                        "throw cancelled: the ball didn't settle within {:.0} mm of the aim point", tc.release_mm
                    )));
                } else {
                    throw_in = Some(0.0);
                }
            }
            // Flick test: time the recovery after a burst of speed. Not while a figure moves the target.
            if tele.phase != Phase::Balance || fig != Figure::Off || throw_at.is_some() || matches!(action, Action::ReturnToLevel(_)) {
                if flick.recovering() && fig == Figure::Off && throw_at.is_none() {
                    emit(Event::Status("flick: the ball was lost".into()));
                }
                flick.reset();
            } else if let Some(r) = flick.update(t0.elapsed().as_secs_f64(), (tele.pos - tele.target).norm(), tele.vel.norm(), &bal.cfg.flick) {
                emit(Event::Status(format!("flick: recovered in {:.1} s, peak {:.0} mm from the target", r.time_s, r.peak_mm)));
                last_recovery = Some(r);
            }
            match &action {
                Action::Hold => {}
                Action::SendWrist(g) => plant.send_wrist(*g).await?,
                Action::ReturnToLevel(_) => {}
            }
            let latency_ms = det.t.elapsed().as_secs_f64() * 1e3;
            match plant.read_wrist().await {
                Ok(s) => {
                    wrist_state = s;
                    bus_errors = 0;
                    for k in 0..3 {
                        charge[k] += s[k].current_ma * dt;
                    }
                }
                Err(e) => {
                    bus_errors += 1;
                    log::warn!("{e:#}");
                    if bus_errors >= 3 {
                        bail!("servo reads failed 3 frames in a row");
                    }
                }
            }
            let snap = Snapshot {
                tele,
                goal: wrist_of(&plant.cmd()),
                present: [wrist_state[0].position, wrist_state[1].position, wrist_state[2].position],
                current: [wrist_state[0].current_ma, wrist_state[1].current_ma, wrist_state[2].current_ma],
                latency_ms,
                control: bal.cfg.control.clone(),
                throw_in,
                figure: fig,
                recovering: flick.recovering(),
                recovery: last_recovery,
            };
            log.write(&snap)?;
            if let Some(e) = &snap.tele.event {
                emit(Event::Status(e.clone()));
            }
            emit(Event::Frame(Box::new(snap)));
            if let Some(plan) = throw_now {
                emit(Event::Status(format!("THROW{throw_note}")));
                bal.end_for_throw();
                let rep = plant.throw(&plan, &bal.cfg.throw).await;
                throws += 1;
                let rep = rep?;
                let tlog = log.path.with_file_name(
                    log.path.file_name().and_then(|n| n.to_str()).unwrap_or("run.csv").replacen("run_", "throw_", 1).replacen("sim_", "throw_sim_", 1)
                        .replace(".csv", &format!("_{throws}.csv")),
                );
                let saved = crate::throw::write_log(&tlog, &plan, &rep, |px| bal.px_to_mm(px));
                emit(Event::Status(format!(
                    "{}; log {}",
                    rep.summary(),
                    match &saved {
                        Ok(()) => tlog.file_name().and_then(|n| n.to_str()).unwrap_or("?").to_string(),
                        Err(e) => format!("not saved: {e:#}"),
                    }
                )));
                let rest = (bal.cfg.throw.hold_s - bal.cfg.throw.record_after_s).max(0.0);
                tokio::time::sleep(Duration::from_secs_f64(rest)).await;
                emit(Event::Status("back to level...".into()));
                plant.move_to(&level, bal.cfg.throw.return_s).await?;
                bal.set_target(Vector2::zeros());
                bal.returned_to_level();
                emit(Event::Status(format!("level: put the ball on the paddle ({throws} throw{} so far)", if throws == 1 { "" } else { "s" })));
                continue;
            }
            if let Action::ReturnToLevel(_) = action {
                plant.move_to(&level, 0.7).await?;
                bal.returned_to_level();
                emit(Event::Status("level: put the ball on the paddle".into()));
            }
        }
    }
    .await;

    log.flush()?;
    let longest = bal.longest();
    let duration = t0.elapsed().as_secs_f64();
    emit(Event::Status("returning to the start pose...".into()));
    let back = plant.move_to(&plant.start_pose(), bal.cfg.poses.move_time_s).await;
    let summary = Summary {
        longest_s: longest,
        duration_s: duration,
        mean_current_ma: [charge[0] / duration, charge[1] / duration, charge[2] / duration],
        log: log.path.clone(),
        error: result.as_ref().err().map(|e| format!("{e:#}")).or_else(|| back.as_ref().err().map(|e| format!("{e:#}"))),
    };
    emit(Event::Finished(summary.clone()));
    Ok(summary)
}
