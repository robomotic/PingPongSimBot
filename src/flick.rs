//! The flick test: push the ball, and time how long the controller takes to bring it back.
//!
//! It gives one number to tune against. A good controller recovers fast *and* without swinging past the centre
//! several times. [`FlickTimer`] watches the ball: a sudden burst of speed starts the clock (a finger flick on the
//! real arm, `Plant::kick_ball` in simulation), and the clock stops once the ball has been close to its target
//! and slow for half a second.

use crate::config::FlickConfig;

/// How long the ball must stay close and slow before it counts as recovered (s).
const CALM_S: f64 = 0.5;

/// Result of one flick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Recovery {
    /// From the flick until the ball was back for good (s).
    pub time_s: f64,
    /// The furthest the ball got from its target (mm).
    pub peak_mm: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct FlickTimer {
    /// While recovering: (time of the flick, furthest distance so far, since when the ball has been calm).
    running: Option<(f64, f64, Option<f64>)>,
}

impl FlickTimer {
    pub fn recovering(&self) -> bool {
        self.running.is_some()
    }

    /// Forget a flick in progress (the ball was lost, or the target started moving).
    pub fn reset(&mut self) {
        self.running = None;
    }

    /// Start the clock now, without waiting for a burst of speed (the simulator's kick).
    pub fn start(&mut self, t: f64, dist_mm: f64) {
        self.running = Some((t, dist_mm, None));
    }

    /// Call every frame with the time (s), the ball's distance from its target (mm) and its speed (mm/s).
    /// Returns the result on the frame the ball counts as recovered.
    pub fn update(&mut self, t: f64, dist_mm: f64, speed_mm_s: f64, cfg: &FlickConfig) -> Option<Recovery> {
        match &mut self.running {
            None => {
                if speed_mm_s > cfg.detect_mm_s {
                    self.running = Some((t, dist_mm, None));
                }
                None
            }
            Some((t0, peak, calm_since)) => {
                *peak = peak.max(dist_mm);
                if dist_mm < cfg.settle_mm && speed_mm_s < cfg.settle_mm_s {
                    let since = *calm_since.get_or_insert(t);
                    if t - since >= CALM_S {
                        let done = Recovery { time_s: since - *t0, peak_mm: *peak };
                        self.running = None;
                        return Some(done);
                    }
                } else {
                    *calm_since = None;
                }
                None
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A ball that is kicked at t = 1 s, swings out to 30 mm and decays back, as (distance, speed) per frame.
    fn trace(t: f64) -> (f64, f64) {
        if t < 1.0 {
            return (2.0, 5.0);
        }
        let s = t - 1.0;
        let envelope = (-1.5 * s).exp();
        (30.0 * envelope * (4.0 * s).sin().abs() + 2.0, 150.0 * envelope * (4.0 * s).cos().abs() + 5.0)
    }

    #[test]
    fn times_a_flick_from_the_burst_of_speed_to_the_calm() {
        let cfg = FlickConfig::default();
        let mut timer = FlickTimer::default();
        let mut result = None;
        for i in 0..(30 * 10) {
            let t = i as f64 / 30.0;
            let (d, v) = trace(t);
            if let Some(r) = timer.update(t, d, v, &cfg) {
                result = Some(r);
                break;
            }
        }
        let r = result.expect("the ball recovered");
        assert!(r.time_s > 0.5 && r.time_s < 3.0, "{r:?}");
        assert!(r.peak_mm > 15.0 && r.peak_mm < 33.0, "{r:?}");
    }

    #[test]
    fn ordinary_balancing_does_not_start_the_clock() {
        let cfg = FlickConfig::default();
        let mut timer = FlickTimer::default();
        for i in 0..300 {
            // A gentle 1 Hz wobble of ±7 mm, like the real arm's.
            let a = std::f64::consts::TAU * i as f64 / 30.0;
            assert_eq!(timer.update(i as f64 / 30.0, 7.0 * a.sin().abs(), 44.0 * a.cos().abs(), &cfg), None);
            assert!(!timer.recovering());
        }
    }
}
