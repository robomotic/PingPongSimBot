//! Balance screen: start/stop, live view of the ball on the blade, live tuning, live statistics.

use super::Ctx;
use crate::analysis::{detrend, dominant_freq, lag_samples, mean, median, percentile};
use crate::balance::{Balancer, Phase};
use crate::run::{run_loop, Cmd, Event, Snapshot, Summary};
use crate::config::{Config, ControlConfig, FigureConfig};
use crate::figure::{self, Figure};
use crate::sim::{SimParams, SimPlant};
use crossterm::event::{KeyCode, KeyEvent, KeyModifiers};
use ratatui::layout::{Constraint, Layout, Rect};
use ratatui::style::{Color, Style, Stylize};
use ratatui::symbols::Marker;
use ratatui::text::{Line, Span};
use ratatui::widgets::canvas::{Canvas, Circle, Line as CLine, Points};
use ratatui::widgets::{Block, Paragraph, Sparkline};
use ratatui::Frame;
use std::collections::VecDeque;
use std::path::PathBuf;
use std::time::Instant;
use tokio::sync::mpsc::{unbounded_channel, UnboundedReceiver, UnboundedSender};

pub const HELP: [&str; 23] = [
    "Space        start (real arm: needs ARMED) · while running: pause / resume (holds level)",
    "Esc          stop: the arm returns to its start pose · when stopped: back to Home",
    "b            simulation: put a ball on the paddle",
    "↑ ↓          choose a setting in the tuning panel (its meaning is shown under the list)",
    "← →          change it (applied live while running)       + / -   coarse / fine steps",
    "0 1 2        presets: 0 weak brake · 1 strong brake · 2 strong brake + slop (the default)",
    "f            roll the ball along a figure: circle → figure of eight → off (set its size and lap time in the panel)",
    "k            flick test: simulation kicks the ball; on the real arm flick it with a finger. The time to recover is shown",
    "s            save the tuning to paddle.toml ([control] and [figure] only)",
    "Enter        after a run: open it in Results",
    "a            ARM / disarm the real arm",
    "",
    "Blade view: grey = blade (Ø150), red = edge limit, dim = deadband, orange = ball, yellow = trail, magenta = tilt.",
    "Up = far side of the blade (away from the gripper), down = handle.",
    "Statistics cover the last 10 s of balancing.",
    "",
    "Throw the ball back (optional):",
    "t            needs ARMED and a balancing ball: 2 s countdown, then a fast flip to the taught end pose",
    "             ([throw] in paddle.toml) and back to level. Any key cancels the countdown.",
    "             It throws when the countdown ends, wherever the ball is (throw.require_aim = true: wait for the aim).",
    "[ ]          throw aim: where on the blade the ball is thrown from (5 mm steps, ±25 mm). Toward the handle (-) throws",
    "             further, toward the far edge (+) a short high lob. Shown as a cyan + on the blade; s saves it.",
    "",
];

pub enum Nav {
    Stay,
    Home,
    Results(Option<PathBuf>),
}

/// One line of the tuning panel: a setting of [`ControlConfig`], how to step it, and what it does in plain words.
#[derive(Clone, Copy)]
struct Param {
    name: &'static str,
    unit: &'static str,
    fine: f64,
    coarse: f64,
    digits: usize,
    /// Most settings live in `[control]`; the figure's size and speed live in `[figure]`.
    get: fn(&ControlConfig, &FigureConfig) -> f64,
    set: fn(&mut ControlConfig, &mut FigureConfig, f64),
    /// Shown under the list while the setting is selected.
    what: &'static str,
}

/// The first `BASIC` settings are the ones to start with; the rest are listed under "advanced".
const BASIC: usize = 2;

const PARAMS: [Param; 11] = [
    Param {
        name: "kp", unit: "rad/mm", fine: 0.0001, coarse: 0.0005, digits: 4,
        get: |c, _| c.kp, set: |c, _, v| c.kp = v,
        what: "Push back: tilt per mm the ball is off centre. Too low: the ball drifts away. Too high: it overshoots and swings.",
    },
    Param {
        name: "kd", unit: "rad·s/mm", fine: 0.0001, coarse: 0.0005, digits: 4,
        get: |c, _| c.kd, set: |c, _, v| c.kd = v,
        what: "Brake: tilt per mm/s of ball speed. Too low: the ball swings. Too high: the wrist jitters, and the servo delay makes it swing again.",
    },
    Param {
        name: "ki", unit: "rad/mm·s", fine: 0.0001, coarse: 0.0005, digits: 4,
        get: |c, _| c.ki, set: |c, _, v| c.ki = v,
        what: "Slowly cancels a steady offset (the ball resting off centre, always on the same side). 0 = off.",
    },
    Param {
        name: "deadband", unit: "mm", fine: 0.5, coarse: 2.0, digits: 1,
        get: |c, _| c.deadband_mm, set: |c, _, v| c.deadband_mm = v,
        what: "A slow ball this close to the centre is left alone. Bigger: calmer wrist, looser hold.",
    },
    Param {
        name: "look-ahead", unit: "ms", fine: 10.0, coarse: 30.0, digits: 0,
        get: |c, _| c.predict_ms, set: |c, _, v| c.predict_ms = v.min(400.0),
        what: "Act on where the ball will be this many ms from now, to make up for the camera and servo delay.",
    },
    Param {
        name: "max tilt", unit: "deg", fine: 0.5, coarse: 2.0, digits: 1,
        get: |c, _| c.max_tilt_deg, set: |c, _, v| c.max_tilt_deg = v.clamp(1.0, 15.0),
        what: "The largest tilt the controller may use. Lower is gentler, but a fast ball may get away.",
    },
    Param {
        name: "slop M5", unit: "ticks", fine: 1.0, coarse: 5.0, digits: 0,
        get: |c, _| c.backlash_ticks[0], set: |c, _, v| c.backlash_ticks[0] = v,
        what: SLOP,
    },
    Param {
        name: "slop M6", unit: "ticks", fine: 1.0, coarse: 5.0, digits: 0,
        get: |c, _| c.backlash_ticks[1], set: |c, _, v| c.backlash_ticks[1] = v,
        what: SLOP,
    },
    Param {
        name: "slop M7", unit: "ticks", fine: 1.0, coarse: 5.0, digits: 0,
        get: |c, _| c.backlash_ticks[2], set: |c, _, v| c.backlash_ticks[2] = v,
        what: SLOP,
    },
    Param {
        name: "figure size", unit: "mm", fine: 1.0, coarse: 5.0, digits: 0,
        get: |_, f| f.radius_mm, set: |_, f, v| f.radius_mm = v.clamp(5.0, figure::MAX_RADIUS_MM),
        what: "How far from the centre the figure goes (f starts a circle or a figure of eight). Bigger is harder to hold.",
    },
    Param {
        name: "figure lap", unit: "s", fine: 0.5, coarse: 2.0, digits: 1,
        get: |_, f| f.period_s, set: |_, f, v| f.period_s = v.clamp(2.0, 30.0),
        what: "Seconds for one lap of the figure. Shorter is faster, and the ball strays further from the line.",
    },
];

const SLOP: &str = "Play in this wrist joint's gears. When the joint reverses, its goal goes this much further to take the play up. 0 = off.";

/// Presets on the keys 0, 1, 2: (name, kp, kd, slop). A preset changes only these fields.
const PROFILES: [(&str, f64, f64, [f64; 3]); 3] = [
    ("weak brake", 0.0017, 0.0008, [0.0, 0.0, 0.0]),
    ("strong brake", 0.0017, 0.002, [0.0, 0.0, 0.0]),
    ("strong brake + slop", 0.0017, 0.002, [4.0, 16.0, 6.0]),
];

fn profile_name(c: &ControlConfig) -> Option<&'static str> {
    PROFILES
        .iter()
        .find(|(_, kp, kd, sl)| (c.kp - kp).abs() < 1e-9 && (c.kd - kd).abs() < 1e-9 && c.backlash_ticks == *sl)
        .map(|p| p.0)
}

enum Run {
    Idle,
    Running { tx: UnboundedSender<Cmd>, rx: UnboundedReceiver<Event>, paused: bool, started: Instant },
    Finished(Summary),
}

#[derive(Default, Clone)]
struct Stats {
    median: f64,
    p95: f64,
    /// Median distance from the figure's line (mm), while a figure is on.
    off_line: Option<f64>,
    osc_x: (f64, f64),
    osc_y: (f64, f64),
    lag_ms: [f64; 3],
    track: [f64; 3],
    current: [f64; 3],
    latency: f64,
    fps: f64,
    deadband_pct: f64,
    n: usize,
}

pub struct BalanceScreen {
    run: Run,
    control: ControlConfig,
    figure_cfg: FigureConfig,
    sel: usize,
    coarse: bool,
    dirty: bool,
    hist: VecDeque<Snapshot>,
    trail: VecDeque<(f64, f64)>,
    msgs: VecDeque<(Instant, String)>,
    stats: Stats,
    stats_at: Instant,
    last: Option<Snapshot>,
    /// When `t` was pressed (the loop's countdown shows up in the next frame).
    throw_req: Option<Instant>,
    /// Throw aim along the handle axis (mm).
    aim: f64,
    /// Throw release radius around the aim point (mm), for the drawing.
    release_r: f64,
}

const HIST_FRAMES: usize = 29 * 20;

impl BalanceScreen {
    pub fn new(ctx: &Ctx) -> Self {
        Self {
            run: Run::Idle,
            control: ctx.cfg.control.clone(),
            figure_cfg: ctx.cfg.figure.clone(),
            sel: 1,
            coarse: false,
            dirty: false,
            hist: VecDeque::new(),
            trail: VecDeque::new(),
            msgs: VecDeque::new(),
            stats: Stats::default(),
            stats_at: Instant::now(),
            last: None,
            throw_req: None,
            aim: ctx.cfg.throw.aim_y_mm.clamp(-ctx.cfg.throw.aim_limit_mm.abs(), ctx.cfg.throw.aim_limit_mm.abs()),
            release_r: ctx.cfg.throw.release_mm,
        }
    }

    pub fn running(&self) -> bool {
        matches!(self.run, Run::Running { .. })
    }

    /// A throw countdown is running (any key cancels it).
    pub fn throw_pending(&self) -> bool {
        self.running()
            && (self.throw_req.is_some_and(|t| t.elapsed().as_millis() < 400)
                || self.last.as_ref().is_some_and(|s| s.tele.phase == Phase::Balance && s.throw_in.is_some()))
    }

    pub fn cancel_throw(&mut self) {
        self.throw_req = None;
        if let Run::Running { tx, .. } = &self.run {
            let _ = tx.send(Cmd::CancelThrow);
        }
    }

    fn request_throw(&mut self, ctx: &mut Ctx) {
        let Run::Running { tx, paused, .. } = &self.run else {
            self.msg("throw: start a run first (Space) and put the ball on the paddle");
            return;
        };
        if *paused {
            self.msg("throw: resume first (Space)");
            return;
        }
        if !ctx.armed() {
            self.msg("press a to ARM first: the throw is a fast, large move");
            return;
        }
        if !self.last.as_ref().is_some_and(|s| s.tele.phase == Phase::Balance) {
            self.msg("throw: wait until the ball is balancing");
            return;
        }
        let _ = tx.send(Cmd::Throw);
        self.throw_req = Some(Instant::now());
        ctx.disarm();
    }

    fn msg(&mut self, m: impl Into<String>) {
        self.msgs.push_back((Instant::now(), m.into()));
        while self.msgs.len() > 6 {
            self.msgs.pop_front();
        }
    }

    pub fn stop(&mut self) {
        if let Run::Running { tx, .. } = &self.run {
            let _ = tx.send(Cmd::Stop);
        }
    }

    /// Config for this run: the user's config with the UI's gains. In simulation, missing poses and calibrations
    /// come from the built-in example (the real arm's values).
    fn run_config(&self, ctx: &Ctx) -> Config {
        let mut cfg = if ctx.sim { ctx.cfg.for_simulation() } else { ctx.cfg.clone() };
        cfg.control = self.control.clone();
        cfg.figure = self.figure_cfg.clone();
        cfg.throw.aim_y_mm = self.aim;
        cfg
    }

    fn start(&mut self, ctx: &mut Ctx) {
        if !ctx.armed() {
            self.msg("press a to ARM first: the arm will move to level");
            return;
        }
        let cfg = self.run_config(ctx);
        let (ctx_tx, mut ctx_rx) = unbounded_channel();
        let (ev_tx, ev_rx) = unbounded_channel();
        let sim = ctx.sim;
        let dir = ctx.log_dir.clone();
        tokio::spawn(async move {
            let etx = ev_tx.clone();
            let emit = move |e: Event| {
                let _ = etx.send(e);
            };
            let res = async {
                let bal = Balancer::new(cfg.clone())?;
                if sim {
                    let seed = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH)?.as_nanos() as u64;
                    let mut p = SimPlant::new(&cfg, SimParams::default(), seed)?;
                    run_loop(&mut p, bal, &dir, &mut ctx_rx, emit).await
                } else {
                    #[cfg(target_os = "linux")]
                    {
                        let _ = ev_tx.send(Event::Status("opening the bus and the camera...".into()));
                        let mut p = crate::plant::RealPlant::open(&cfg).await?;
                        run_loop(&mut p, bal, &dir, &mut ctx_rx, emit).await
                    }
                    #[cfg(not(target_os = "linux"))]
                    {
                        anyhow::bail!("the real arm needs Linux")
                    }
                }
            }
            .await;
            if let Err(e) = res {
                let _ = ev_tx.send(Event::Finished(Summary {
                    longest_s: 0.0,
                    duration_s: 0.0,
                    mean_current_ma: [0.0; 3],
                    log: PathBuf::new(),
                    error: Some(format!("{e:#}")),
                }));
            }
        });
        self.hist.clear();
        self.trail.clear();
        self.last = None;
        self.stats = Stats::default();
        self.run = Run::Running { tx: ctx_tx, rx: ev_rx, paused: false, started: Instant::now() };
        self.msg(if sim { "simulation started: press b to put a ball on the paddle" } else { "starting..." });
        ctx.disarm();
    }

    /// Drain events from the running loop (called every UI tick).
    pub fn pump(&mut self, _ctx: &mut Ctx) {
        let mut events = Vec::new();
        if let Run::Running { rx, .. } = &mut self.run {
            while let Ok(e) = rx.try_recv() {
                events.push(e);
            }
        }
        for e in events {
            match e {
                Event::Status(s) => self.msg(s),
                Event::Frame(f) => {
                    if f.tele.phase == Phase::Balance {
                        if let Some(b) = f.tele.ball {
                            self.trail.push_back((b.x, b.y));
                            while self.trail.len() > 30 {
                                self.trail.pop_front();
                            }
                        }
                    } else {
                        self.trail.clear();
                    }
                    self.hist.push_back((*f).clone());
                    while self.hist.len() > HIST_FRAMES {
                        self.hist.pop_front();
                    }
                    self.last = Some(*f);
                }
                Event::Finished(s) => {
                    match &s.error {
                        Some(e) => self.msg(format!("stopped: {e}")),
                        None => self.msg(format!("finished: longest balance {:.1} s", s.longest_s)),
                    }
                    self.run = Run::Finished(s);
                }
            }
        }
        if self.stats_at.elapsed().as_millis() > 500 {
            self.stats_at = Instant::now();
            self.stats = self.compute_stats();
        }
    }

    fn compute_stats(&self) -> Stats {
        let w: Vec<&Snapshot> = self.hist.iter().rev().take(29 * 10).filter(|s| s.tele.phase == Phase::Balance).collect();
        let mut st = Stats { n: w.len(), ..Default::default() };
        if w.len() < 30 {
            return st;
        }
        let w: Vec<&Snapshot> = w.into_iter().rev().collect();
        let r: Vec<f64> = w.iter().map(|s| s.tele.pos.norm()).collect();
        st.median = median(&r);
        st.p95 = percentile(&r, 95.0);
        let on_figure: Vec<f64> = w.iter().filter(|s| s.figure != Figure::Off).map(|s| (s.tele.pos - s.tele.target).norm()).collect();
        st.off_line = (on_figure.len() >= 30).then(|| median(&on_figure));
        let dt_all: Vec<f64> = w.windows(2).map(|p| p[1].tele.t.saturating_duration_since(p[0].tele.t).as_secs_f64()).collect();
        let dt = median(&dt_all).max(1e-3);
        st.fps = 1.0 / dt;
        let xs: Vec<f64> = w.iter().map(|s| s.tele.pos.x).collect();
        let ys: Vec<f64> = w.iter().map(|s| s.tele.pos.y).collect();
        let sm = ((3.0 / dt) as usize).max(3);
        st.osc_x = dominant_freq(&detrend(&xs, sm), dt, 0.2, 3.0);
        st.osc_y = dominant_freq(&detrend(&ys, sm), dt, 0.2, 3.0);
        for k in 0..3 {
            let g: Vec<f64> = w.iter().map(|s| s.goal[k] as f64).collect();
            let p: Vec<f64> = w.iter().map(|s| s.present[k] as f64).collect();
            st.lag_ms[k] = lag_samples(&g, &p, 12) as f64 * dt * 1e3;
            st.track[k] = mean(&g.iter().zip(&p).map(|(a, b)| (a - b).abs()).collect::<Vec<_>>());
            st.current[k] = mean(&w.iter().map(|s| s.current[k]).collect::<Vec<_>>());
        }
        st.latency = median(&w.iter().map(|s| s.latency_ms).collect::<Vec<_>>());
        let db = self.control.deadband_mm;
        let quiet = w.iter().filter(|s| s.tele.pos.norm() < db && s.tele.vel.norm() < self.control.deadband_speed_mm_s).count();
        st.deadband_pct = 100.0 * quiet as f64 / w.len() as f64;
        st
    }

    fn apply_control(&mut self) {
        self.dirty = true;
        if let Run::Running { tx, .. } = &self.run {
            let _ = tx.send(Cmd::SetControl(self.control.clone()));
        }
    }

    pub fn key(&mut self, k: KeyEvent, ctx: &mut Ctx) -> Nav {
        let step = |p: &Param, coarse: bool| if coarse { p.coarse } else { p.fine };
        match k.code {
            KeyCode::Up => self.sel = self.sel.saturating_sub(1),
            KeyCode::Down => self.sel = (self.sel + 1).min(PARAMS.len() - 1),
            KeyCode::Left | KeyCode::Right => {
                let p = PARAMS[self.sel];
                let d = step(&p, self.coarse || k.modifiers.contains(KeyModifiers::SHIFT));
                let v = (p.get)(&self.control, &self.figure_cfg) + if k.code == KeyCode::Right { d } else { -d };
                let r = 10f64.powi(p.digits as i32 + 1);
                let figure_before = self.figure_cfg.clone();
                (p.set)(&mut self.control, &mut self.figure_cfg, ((v * r).round() / r).max(0.0));
                if self.figure_cfg != figure_before {
                    self.dirty = true;
                    if let Run::Running { tx, .. } = &self.run {
                        let _ = tx.send(Cmd::SetFigureConfig(self.figure_cfg.clone()));
                    }
                } else {
                    self.apply_control();
                }
            }
            KeyCode::Char('+') | KeyCode::Char('=') => self.coarse = true,
            KeyCode::Char('-') | KeyCode::Char('_') => self.coarse = false,
            KeyCode::Char(c @ ('0' | '1' | '2')) => {
                let (name, kp, kd, sl) = PROFILES[c as usize - '0' as usize];
                self.control.kp = kp;
                self.control.kd = kd;
                self.control.backlash_ticks = sl;
                self.apply_control();
                self.msg(format!("preset: {name}"));
            }
            KeyCode::Char('s') => {
                let res = Config::load(&ctx.cfg_path).and_then(|mut c| {
                    c.control = self.control.clone();
                    c.figure = self.figure_cfg.clone();
                    c.throw.aim_y_mm = self.aim;
                    let text = toml::to_string_pretty(&c)?;
                    std::fs::write(&ctx.cfg_path, text)?;
                    Ok(c)
                });
                match res {
                    Ok(c) => {
                        ctx.cfg.control = c.control;
                        ctx.cfg.figure = c.figure;
                        ctx.cfg.throw.aim_y_mm = c.throw.aim_y_mm;
                        self.dirty = false;
                        self.msg(format!("saved tuning to {}", ctx.cfg_path.display()));
                    }
                    Err(e) => self.msg(format!("save failed: {e:#}")),
                }
            }
            KeyCode::Char('t') => self.request_throw(ctx),
            KeyCode::Char('k') => match &self.run {
                Run::Running { tx, .. } => {
                    let _ = tx.send(Cmd::Kick);
                }
                _ => self.msg("flick: start a run and put the ball on the paddle first"),
            },
            KeyCode::Char('f') => match &self.run {
                Run::Running { tx, .. } => {
                    let now = self.last.as_ref().map_or(Figure::Off, |s| s.figure);
                    let _ = tx.send(Cmd::SetFigure(now.next()));
                }
                _ => self.msg("figure: start a run and put the ball on the paddle first"),
            },
            KeyCode::Char(c @ ('[' | ']')) => {
                let lim = ctx.cfg.throw.aim_limit_mm.abs();
                self.aim = (self.aim + if c == ']' { 5.0 } else { -5.0 }).clamp(-lim, lim);
                self.dirty = true;
                if let Run::Running { tx, .. } = &self.run {
                    let _ = tx.send(Cmd::SetAim(self.aim));
                }
                let what = if self.aim < -5.0 { "toward the handle: longer throw" } else if self.aim > 5.0 { "toward the far edge: shorter, higher lob" } else { "centre" };
                self.msg(format!("throw aim {:+.0} mm ({what})", self.aim));
            }
            KeyCode::Char('b') => {
                if let Run::Running { tx, .. } = &self.run {
                    if ctx.sim {
                        let _ = tx.send(Cmd::PlaceBall);
                    }
                }
            }
            KeyCode::Char(' ') => match &mut self.run {
                Run::Running { tx, paused, .. } => {
                    *paused = !*paused;
                    let _ = tx.send(Cmd::Pause(*paused));
                }
                _ => self.start(ctx),
            },
            KeyCode::Enter => {
                if let Run::Finished(s) = &self.run {
                    let p = s.log.clone();
                    return Nav::Results(if p.as_os_str().is_empty() { None } else { Some(p) });
                }
            }
            KeyCode::Esc | KeyCode::Char('q') => match &self.run {
                Run::Running { tx, .. } => {
                    let _ = tx.send(Cmd::Stop);
                    self.msg("stopping: returning to the start pose");
                }
                _ => return Nav::Home,
            },
            _ => {}
        }
        Nav::Stay
    }

    pub fn keys(&self, ctx: &Ctx) -> Vec<(&'static str, &'static str)> {
        let mut v = match &self.run {
            Run::Idle | Run::Finished(_) => {
                let mut v = vec![("Space", "start")];
                if !ctx.sim {
                    v.insert(0, ("a", "arm"));
                }
                if matches!(self.run, Run::Finished(_)) {
                    v.push(("Enter", "results"));
                }
                v.push(("Esc", "home"));
                v
            }
            Run::Running { paused, .. } => {
                if self.throw_pending() {
                    return vec![("any key", "cancel the throw")];
                }
                let mut v = vec![("Space", if *paused { "resume" } else { "pause" }), ("Esc", "stop"), ("f", "figure"), ("k", "flick"), ("t", "throw")];
                if ctx.sim {
                    v.push(("b", "ball"));
                }
                v
            }
        };
        v.extend([("↑↓", "param"), ("←→", "change"), ("0/1/2", "preset"), ("s", "save"), ("?", "help")]);
        v
    }

    // ---------------------------------------------------------------------------------------------------------

    pub fn draw(&self, f: &mut Frame, area: Rect, ctx: &Ctx) {
        let status_h = if area.height >= 40 { 8 } else { 5 };
        let [top, spark, bottom] = Layout::vertical([Constraint::Min(16), Constraint::Length(4), Constraint::Length(status_h)]).areas(area);
        let blade_w = (top.height.saturating_sub(0) * 2 + 2).min(top.width / 2);
        let [blade, right] = Layout::horizontal([Constraint::Length(blade_w), Constraint::Min(30)]).areas(top);
        let [tune, stats] = Layout::vertical([Constraint::Length(PARAMS.len() as u16 + 9), Constraint::Min(0)]).areas(right);
        self.draw_blade(f, blade);
        self.draw_tuning(f, tune);
        self.draw_stats(f, stats, ctx);
        self.draw_spark(f, spark);
        self.draw_status(f, bottom);
    }

    fn draw_blade(&self, f: &mut Frame, area: Rect) {
        let db = self.control.deadband_mm;
        let ball = self.last.as_ref().and_then(|s| s.tele.ball);
        let tilt = self.last.as_ref().map(|s| s.tele.tilt);
        let trail: Vec<(f64, f64)> = self.trail.iter().copied().collect();
        let phase = self.last.as_ref().map(|s| (s.tele.phase, s.tele.paused));
        let throw_in = self.last.as_ref().and_then(|s| s.throw_in).filter(|_| self.running());
        let aim = self.aim;
        let pending = throw_in.is_some();
        // The figure's line, and the point on it the ball is being held at.
        let fig = self.last.as_ref().map_or(Figure::Off, |s| s.figure);
        let radius = self.figure_cfg.radius_mm;
        let fig_line: Vec<(f64, f64)> = if fig == Figure::Off || !self.running() {
            Vec::new()
        } else {
            (0..120).map(|i| figure::point(fig, radius, 1.0, i as f64 / 120.0).0).map(|p| (p.x, p.y)).collect()
        };
        let target = self.last.as_ref().map(|s| s.tele.target).filter(|_| !fig_line.is_empty());
        let release_r = self.release_r;
        let title = match (&self.run, phase) {
            (Run::Running { .. }, Some((Phase::Balance, _))) if throw_in.is_some() => {
                let t = throw_in.unwrap_or(0.0);
                if t > 0.0 {
                    let total = 2.0f64.max(t);
                    let n = ((t / total) * 10.0).ceil() as usize;
                    format!(" THROW in {t:.1} s {}{} · any key cancels ", "█".repeat(n), "░".repeat(10 - n.min(10)))
                } else {
                    " THROW: waiting for the ball to reach the aim (throw.require_aim) · any key cancels ".to_string()
                }
            }
            (Run::Running { .. }, Some((_, true))) => " blade · paused ".to_string(),
            (Run::Running { .. }, Some((Phase::Balance, _))) if fig != Figure::Off => {
                format!(" blade · rolling a {} · {:.1} s ", fig.name(), self.last.as_ref().map_or(0.0, |s| s.tele.balance_s))
            }
            (Run::Running { .. }, Some((Phase::Balance, _))) => {
                format!(" blade · balancing {:.1} s ", self.last.as_ref().map_or(0.0, |s| s.tele.balance_s))
            }
            (Run::Running { .. }, _) => " blade · waiting for the ball ".to_string(),
            _ => " blade (top view) ".to_string(),
        };
        let canvas = Canvas::default()
            .block(Block::bordered().title(title))
            .marker(Marker::Braille)
            .x_bounds([-85.0, 85.0])
            .y_bounds([-85.0, 85.0])
            .paint(move |c| {
                c.draw(&Circle { x: 0.0, y: 0.0, radius: 75.0, color: Color::Gray });
                c.draw(&Circle { x: 0.0, y: 0.0, radius: 65.0, color: Color::Red });
                c.draw(&Circle { x: 0.0, y: 0.0, radius: db.max(1.0), color: Color::DarkGray });
                c.draw(&CLine { x1: -6.0, y1: 0.0, x2: 6.0, y2: 0.0, color: Color::DarkGray });
                c.draw(&CLine { x1: 0.0, y1: -6.0, x2: 0.0, y2: 6.0, color: Color::DarkGray });
                if let Some(t) = tilt {
                    // Tilt arrow: where the controller pushes the ball (1 deg = 6 mm).
                    let k = 6.0 * 180.0 / std::f64::consts::PI;
                    c.draw(&CLine { x1: 0.0, y1: 0.0, x2: t.x * k, y2: t.y * k, color: Color::Magenta });
                }
                c.layer();
                c.draw(&Points { coords: &trail, color: Color::Yellow });
                if let Some(b) = ball {
                    // Solid orange disc (Ø40 mm ball): concentric rings fill it in Braille.
                    let orange = Color::Indexed(208);
                    let mut r = 20.0;
                    while r > 0.5 {
                        c.draw(&Circle { x: b.x, y: b.y, radius: r, color: orange });
                        r -= 1.2;
                    }
                }
                // The figure's line and the point the ball is held at, on top of the ball so they stay visible.
                c.layer();
                c.draw(&Points { coords: &fig_line, color: Color::Cyan });
                if let Some(t) = target {
                    c.draw(&Circle { x: t.x, y: t.y, radius: 3.0, color: Color::White });
                }
                // Throw aim point (cyan +), and the release circle while a throw is pending.
                let ay = aim;
                c.draw(&CLine { x1: -5.0, y1: ay, x2: 5.0, y2: ay, color: Color::Cyan });
                c.draw(&CLine { x1: 0.0, y1: ay - 5.0, x2: 0.0, y2: ay + 5.0, color: Color::Cyan });
                if pending {
                    c.draw(&Circle { x: 0.0, y: ay, radius: release_r, color: Color::Cyan });
                }
                c.print(-12.0, 80.0, Line::from("far").fg(Color::DarkGray));
                c.print(-18.0, -84.0, Line::from("handle").fg(Color::DarkGray));
            });
        f.render_widget(canvas, area);
    }

    fn draw_tuning(&self, f: &mut Frame, area: Rect) {
        let dim = Style::new().fg(Color::DarkGray);
        let mut lines = vec![Line::from(Span::styled(" start here", dim))];
        for (i, p) in PARAMS.iter().enumerate() {
            if i == BASIC {
                lines.push(Line::from(Span::styled(" advanced", dim)));
            }
            let v = (p.get)(&self.control, &self.figure_cfg);
            let sel = i == self.sel;
            let val = format!("{:>9.*}", p.digits, v);
            let style = if sel { Style::new().fg(Color::Black).bg(Color::Cyan).bold() } else { Style::new() };
            lines.push(Line::from(vec![
                Span::raw(if sel { " ▸ " } else { "   " }),
                Span::styled(format!("{:<11}", p.name), style),
                Span::raw(" "),
                Span::styled(val, if sel { Style::new().bold() } else { Style::new() }),
                Span::styled(format!(" {}", p.unit), Style::new().fg(Color::DarkGray)),
                Span::raw(if sel { "   ◂ ▸" } else { "" }),
            ]));
        }
        lines.push(Line::from(vec![
            Span::raw("   "),
            Span::styled(format!("{:<11}", "throw aim"), Style::new()),
            Span::raw(" "),
            Span::styled(format!("{:>+9.0}", self.aim), Style::new().fg(Color::Cyan)),
            Span::styled(" mm  [ ]", Style::new().fg(Color::DarkGray)),
        ]));
        lines.push(Line::from(Span::styled(
            format!(
                "   step {}   preset {}",
                if self.coarse { "coarse (+)" } else { "fine (-)" },
                profile_name(&self.control).unwrap_or("custom")
            ),
            Style::new().fg(Color::DarkGray),
        )));
        // What the selected setting does, in plain words.
        lines.push(Line::from(""));
        lines.push(Line::from(Span::styled(format!(" {}", PARAMS[self.sel].what), Style::new().fg(Color::Cyan))));
        let title = if self.dirty { " live tuning · unsaved (s) " } else { " live tuning " };
        f.render_widget(Paragraph::new(lines).wrap(ratatui::widgets::Wrap { trim: false }).block(Block::bordered().title(title)), area);
    }

    fn draw_stats(&self, f: &mut Frame, area: Rect, ctx: &Ctx) {
        let s = &self.stats;
        let dim = Style::new().fg(Color::DarkGray);
        let num = |v: f64, d: usize| if v.is_finite() { format!("{v:.d$}") } else { "–".into() };
        let mut lines = Vec::new();
        if let Some(l) = &self.last {
            let t = &l.tele;
            lines.push(Line::from(format!(
                " ball  {}{}   tilt x {:+.1}° y {:+.1}°   longest {:.1} s",
                t.ball.map_or("not seen".to_string(), |b| format!("({:+.0}, {:+.0}) mm", b.x, b.y)),
                t.height_mm.map_or(String::new(), |h| format!("  height {h:+.0}")),
                t.tilt.x.to_degrees(),
                t.tilt.y.to_degrees(),
                t.longest_s.max(t.balance_s)
            )));
        } else {
            lines.push(Line::from(Span::styled(
                if ctx.sim { " press Space to start the simulation" } else { " press a, then Space: the arm goes to level" },
                dim,
            )));
        }
        if s.n >= 30 {
            lines.push(Line::from(format!(" offset   median {} mm   p95 {} mm", num(s.median, 1), num(s.p95, 1))));
            let snap = self.last.as_ref();
            if snap.is_some_and(|l| l.recovering) {
                lines.push(Line::from(Span::styled(" flick    recovering...", Style::new().fg(Color::Yellow))));
            } else if let Some(r) = snap.and_then(|l| l.recovery).filter(|_| s.off_line.is_none()) {
                lines.push(Line::from(format!(" flick    last recovery {:.1} s   peak {:.0} mm", r.time_s, r.peak_mm)));
            }
            if let Some(d) = s.off_line {
                lines.push(Line::from(Span::styled(format!(" figure   off the line: median {} mm", num(d, 1)), Style::new().fg(Color::Cyan))));
            }
            lines.push(Line::from(format!(
                " wobble   x {} Hz ±{} mm   y {} Hz ±{} mm",
                num(s.osc_x.0, 2),
                num(s.osc_x.1, 1),
                num(s.osc_y.0, 2),
                num(s.osc_y.1, 1)
            )));
            lines.push(Line::from(format!(
                " current  M5 {} · M6 {} · M7 {} mA",
                num(s.current[0], 0),
                num(s.current[1], 0),
                num(s.current[2], 0)
            )));
            lines.push(Line::from(format!(
                " servo    lag {}/{}/{} ms   miss {}/{}/{} ticks",
                num(s.lag_ms[0], 0),
                num(s.lag_ms[1], 0),
                num(s.lag_ms[2], 0),
                num(s.track[0], 0),
                num(s.track[1], 0),
                num(s.track[2], 0)
            )));
            lines.push(Line::from(format!(
                " loop     {} fps   latency {} ms   deadband {}%",
                num(s.fps, 1),
                num(s.latency, 1),
                num(s.deadband_pct, 0)
            )));
        } else if self.running() {
            lines.push(Line::from(Span::styled(" statistics appear after a few seconds of balancing", dim)));
        }
        if let Run::Finished(sum) = &self.run {
            lines.push(Line::from(""));
            lines.push(Line::from(vec![
                Span::styled(" last run ", Style::new().bold()),
                Span::raw(format!(
                    "longest {:.1} s · {:.0} s · mean mA {:.0}/{:.0}/{:.0}",
                    sum.longest_s, sum.duration_s, sum.mean_current_ma[0], sum.mean_current_ma[1], sum.mean_current_ma[2]
                )),
            ]));
            if !sum.log.as_os_str().is_empty() {
                lines.push(Line::from(Span::styled(format!(" {}  (Enter: results)", sum.log.display()), dim)));
            }
        }
        f.render_widget(Paragraph::new(lines).block(Block::bordered().title(" statistics (last 10 s) ")), area);
    }

    fn draw_spark(&self, f: &mut Frame, area: Rect) {
        let n = area.width.saturating_sub(2) as usize;
        let data: Vec<u64> = self
            .hist
            .iter()
            .rev()
            .take(n)
            .map(|s| if s.tele.phase == Phase::Balance { s.tele.pos.norm().min(80.0).round() as u64 } else { 0 })
            .collect::<Vec<_>>()
            .into_iter()
            .rev()
            .collect();
        f.render_widget(
            Sparkline::default()
                .block(Block::bordered().title(" distance from centre (mm, last frames; full height = 40 mm) "))
                .data(&data[..])
                .max(40)
                .style(Style::new().fg(Color::Yellow)),
            area,
        );
    }

    fn draw_status(&self, f: &mut Frame, area: Rect) {
        let started = match &self.run {
            Run::Running { started, .. } => Some(*started),
            _ => None,
        };
        let lines: Vec<Line> = self
            .msgs
            .iter()
            .rev()
            .take(area.height.saturating_sub(2) as usize)
            .rev()
            .map(|(t, m)| {
                let ts = started.map_or(String::new(), |s| format!("{:>6.1}s ", t.saturating_duration_since(s).as_secs_f64()));
                Line::from(vec![Span::styled(ts, Style::new().fg(Color::DarkGray)), Span::raw(m.clone())])
            })
            .collect();
        f.render_widget(Paragraph::new(lines).block(Block::bordered().title(" status ")), area);
    }
}
