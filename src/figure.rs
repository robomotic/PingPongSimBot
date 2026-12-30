//! Figures for the ball to roll along: instead of holding the ball at the centre, the balancer follows a target
//! point that moves along a circle or a figure of eight.
//!
//! Pure geometry: [`point`] says where the target is, and how fast it moves, at a given moment. The loop
//! (`run.rs`) feeds that to `Balancer::set_moving_target` every frame.

use nalgebra::Vector2;
use std::f64::consts::TAU;

/// Largest figure radius (mm). Further out the real balancer rarely holds the ball (the blade's edge is at 75 mm).
pub const MAX_RADIUS_MM: f64 = 30.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Figure {
    /// Hold the ball at the centre.
    #[default]
    Off,
    Circle,
    /// A figure of eight lying on its side: wide sideways (x), where the camera sees best.
    Eight,
}

impl Figure {
    /// The next one, for a key that cycles through them.
    pub fn next(self) -> Self {
        match self {
            Figure::Off => Figure::Circle,
            Figure::Circle => Figure::Eight,
            Figure::Eight => Figure::Off,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Figure::Off => "off",
            Figure::Circle => "circle",
            Figure::Eight => "figure of eight",
        }
    }
}

/// Target position (blade mm) and velocity (mm/s) on the figure.
/// `turns` counts laps: 0.25 is a quarter of the way round, 1.0 is back at the start.
/// One lap takes `period_s`; the velocity is needed so the controller's brake does not fight the motion.
pub fn point(figure: Figure, radius_mm: f64, period_s: f64, turns: f64) -> (Vector2<f64>, Vector2<f64>) {
    let (r, a) = (radius_mm, TAU * turns);
    let w = TAU / period_s.max(0.1); // rad/s
    match figure {
        Figure::Off => (Vector2::zeros(), Vector2::zeros()),
        // Starts at the centre of the right-hand edge and goes anticlockwise.
        Figure::Circle => (Vector2::new(r * a.cos(), r * a.sin()), Vector2::new(-r * w * a.sin(), r * w * a.cos())),
        // x swings once per lap, y twice and half as far: that draws an 8 on its side, starting at the centre.
        Figure::Eight => (
            Vector2::new(r * a.sin(), 0.5 * r * (2.0 * a).sin()),
            Vector2::new(r * w * a.cos(), r * w * (2.0 * a).cos()),
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn figures_close_and_stay_inside_their_radius() {
        for fig in [Figure::Circle, Figure::Eight] {
            for i in 0..100 {
                let turns = i as f64 / 100.0;
                let (p, _) = point(fig, 20.0, 8.0, turns);
                assert!(p.norm() <= 20.0 * 1.12 + 1e-9, "{fig:?} at {turns}: {p:?}");
                let (again, _) = point(fig, 20.0, 8.0, turns + 1.0);
                assert!((p - again).norm() < 1e-9, "{fig:?} does not close");
            }
        }
    }

    #[test]
    fn velocity_is_the_rate_of_change_of_position() {
        let (period, h) = (8.0, 1e-5);
        for fig in [Figure::Circle, Figure::Eight] {
            for i in 0..20 {
                let t = i as f64 * 0.37;
                let (p0, v) = point(fig, 20.0, period, t / period);
                let (p1, _) = point(fig, 20.0, period, (t + h) / period);
                assert!(((p1 - p0) / h - v).norm() < 1e-2, "{fig:?} at {t} s");
            }
        }
    }
}
