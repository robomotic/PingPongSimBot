//! Image -> blade coordinates (homography), ball position/velocity filtering, and the ball's height above the
//! blade from its size in the picture ([`CameraGeometry`]).

use anyhow::{bail, Result};
use nalgebra::{DMatrix, Matrix3, Vector2, Vector3};

#[derive(Debug, Clone, Copy)]
pub struct Homography(pub Matrix3<f64>);

impl Homography {
    pub fn from_row_major(h: &[f64; 9]) -> Self {
        Self(Matrix3::from_row_slice(h))
    }

    pub fn to_row_major(&self) -> [f64; 9] {
        let m = self.0;
        [m[(0, 0)], m[(0, 1)], m[(0, 2)], m[(1, 0)], m[(1, 1)], m[(1, 2)], m[(2, 0)], m[(2, 1)], m[(2, 2)]]
    }

    /// Blade mm -> pixel.
    pub fn inverse(&self) -> Option<Self> {
        self.0.try_inverse().map(Self)
    }

    pub fn apply(&self, p: Vector2<f64>) -> Vector2<f64> {
        let r = self.0 * Vector3::new(p.x, p.y, 1.0);
        Vector2::new(r.x / r.z, r.y / r.z)
    }

    /// Direct linear transform from >= 4 correspondences (pixel -> mm), solved by SVD.
    pub fn fit(src: &[Vector2<f64>], dst: &[Vector2<f64>]) -> Result<Self> {
        if src.len() < 4 || src.len() != dst.len() {
            bail!("need at least 4 point pairs");
        }
        // Normalise pixel coordinates for conditioning.
        let n = src.len() as f64;
        let c = src.iter().fold(Vector2::zeros(), |a, p| a + p) / n;
        let s = (2.0f64).sqrt() / (src.iter().map(|p| (p - c).norm()).sum::<f64>() / n).max(1e-9);
        let t = Matrix3::new(s, 0.0, -s * c.x, 0.0, s, -s * c.y, 0.0, 0.0, 1.0);

        // Pad to at least 9 rows: nalgebra's thin SVD of an 8x9 matrix would drop the null vector.
        let rows = (2 * src.len()).max(9);
        let mut a = DMatrix::<f64>::zeros(rows, 9);
        for (i, (p, q)) in src.iter().zip(dst).enumerate() {
            let x = s * (p.x - c.x);
            let y = s * (p.y - c.y);
            let (u, v) = (q.x, q.y);
            let r0 = [-x, -y, -1.0, 0.0, 0.0, 0.0, u * x, u * y, u];
            let r1 = [0.0, 0.0, 0.0, -x, -y, -1.0, v * x, v * y, v];
            for k in 0..9 {
                a[(2 * i, k)] = r0[k];
                a[(2 * i + 1, k)] = r1[k];
            }
        }
        let svd = a.svd(false, true);
        let vt = svd.v_t.ok_or_else(|| anyhow::anyhow!("SVD failed"))?;
        let (imin, _) = svd
            .singular_values
            .iter()
            .enumerate()
            .min_by(|a, b| a.1.partial_cmp(b.1).unwrap())
            .unwrap();
        let h = vt.row(imin);
        let hn = Matrix3::new(h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], h[8]);
        let full = hn * t;
        Ok(Self(full / full[(2, 2)]))
    }
}

/// Alpha-beta filter with variable time step.
#[derive(Debug, Clone)]
pub struct AlphaBeta {
    alpha: f64,
    beta: f64,
    pub pos: Vector2<f64>,
    pub vel: Vector2<f64>,
    initialised: bool,
}

impl AlphaBeta {
    pub fn new(alpha: f64, beta: f64) -> Self {
        Self { alpha, beta, pos: Vector2::zeros(), vel: Vector2::zeros(), initialised: false }
    }

    pub fn reset(&mut self) {
        self.initialised = false;
        self.vel = Vector2::zeros();
    }

    pub fn set_gains(&mut self, alpha: f64, beta: f64) {
        self.alpha = alpha;
        self.beta = beta;
    }

    /// `accel` is the model acceleration (from the commanded tilt), used in the prediction step.
    pub fn update(&mut self, z: Vector2<f64>, dt: f64, accel: Vector2<f64>) {
        if !self.initialised {
            self.pos = z;
            self.vel = Vector2::zeros();
            self.initialised = true;
            return;
        }
        let dt = dt.clamp(1e-3, 0.2);
        let pred = self.pos + self.vel * dt + accel * (0.5 * dt * dt);
        let pred_v = self.vel + accel * dt;
        let r = z - pred;
        self.pos = pred + r * self.alpha;
        self.vel = pred_v + r * (self.beta / dt);
    }

    /// Position `ahead` seconds in the future.
    pub fn predict(&self, ahead: f64, accel: Vector2<f64>) -> Vector2<f64> {
        self.pos + self.vel * ahead + accel * (0.5 * ahead * ahead)
    }
}

/// Where the camera sits relative to the blade, worked out from the camera map alone.
///
/// The camera looks along the blade's y axis (from the handle side) at a shallow angle. Two facts in the map give
/// its position: how much shorter a millimetre looks near/far than sideways (the viewing angle), and how much
/// smaller things get from the near marks to the far marks (the distance).
///
/// With that, the ball's **size** in the picture gives its height above the blade. A lifted ball looks as if it
/// had moved to the far side, where a ball lying on the blade would look smaller. If it looks `R` times bigger
/// than a ball lying there would, similar triangles give `height = camera_height * (1 - 1/sqrt(R))`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraGeometry {
    /// Camera height above the plane through the centre of a ball lying on the blade (mm).
    pub height_mm: f64,
    /// How far behind the blade centre (toward the handle) the camera is, along the blade (mm).
    pub back_mm: f64,
}

impl CameraGeometry {
    /// Rough camera position from the camera map. None if the map does not look like a camera on the handle
    /// side looking across the blade.
    pub fn from_homography(map: &Homography) -> Option<Self> {
        let to_px = map.inverse()?;
        let px_per_mm = |a: (f64, f64), b: (f64, f64)| {
            let (a, b) = (Vector2::new(a.0, a.1), Vector2::new(b.0, b.1));
            (to_px.apply(b) - to_px.apply(a)).norm() / (b - a).norm()
        };
        // Viewing angle above the blade: a millimetre along the line of sight looks sin(angle) as long as one across it.
        let sin = px_per_mm((0.0, -5.0), (0.0, 5.0)) / px_per_mm((-5.0, 0.0), (5.0, 0.0));
        if !(0.02..0.98).contains(&sin) {
            return None;
        }
        let cos = (1.0 - sin * sin).sqrt();
        // Distance: sizes shrink in proportion to distance. Compare the sideways scale 40 mm nearer and 40 mm further.
        let m = 40.0;
        let ratio = px_per_mm((-5.0, -m), (5.0, -m)) / px_per_mm((-5.0, m), (5.0, m)); // = far distance / near distance
        if !(ratio > 1.02 && ratio.is_finite()) {
            return None;
        }
        // (d² + 2 m d cos + m²) = ratio² (d² - 2 m d cos + m²), solved for the distance d to the blade centre.
        let (a, b, c) = (ratio * ratio - 1.0, -2.0 * m * cos * (ratio * ratio + 1.0), m * m * (ratio * ratio - 1.0));
        let d = (-b + (b * b - 4.0 * a * c).max(0.0).sqrt()) / (2.0 * a);
        Some(Self { height_mm: d * sin, back_mm: d * cos })
    }

    /// Distance from the camera to a point on the blade (mm).
    pub fn distance_mm(&self, p: Vector2<f64>) -> f64 {
        (p.x * p.x + (self.back_mm + p.y).powi(2) + self.height_mm * self.height_mm).sqrt()
    }

    /// Blob area of a ball lying on the blade at `p`, given its area at the blade centre.
    pub fn area_on_blade(&self, p: Vector2<f64>, area_at_centre: f64) -> f64 {
        area_at_centre * (self.distance_mm(Vector2::zeros()) / self.distance_mm(p)).powi(2)
    }

    /// Height of the ball above the blade (mm) from where it *appears* to be on the blade and how big it looks.
    /// About 0 for a ball lying on the blade. Noisy: good to a millimetre for a still ball, several for a rolling one.
    pub fn ball_height_mm(&self, apparent: Vector2<f64>, area: f64, area_at_centre: f64) -> f64 {
        let bigger = (area / self.area_on_blade(apparent, area_at_centre)).max(1e-6).sqrt();
        self.height_mm * (1.0 - 1.0 / bigger)
    }

    /// The other way round, for the simulator: a ball really at `p`, lifted by `height`, appears at the returned
    /// blade position with the returned blob area.
    pub fn appearance(&self, p: Vector2<f64>, height: f64, area_at_centre: f64) -> (Vector2<f64>, f64) {
        let camera = Vector2::new(0.0, -self.back_mm);
        let stretch = self.height_mm / (self.height_mm - height).max(1.0);
        let apparent = camera + (p - camera) * stretch;
        // Lifting the ball brings it `stretch` times closer than the spot it appears on.
        (apparent, self.area_on_blade(apparent, area_at_centre) * stretch * stretch)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_position_from_the_real_map_and_height_round_trip() {
        let map = Homography::from_row_major(&crate::config::Config::example().camera.homography.unwrap());
        let cam = CameraGeometry::from_homography(&map).unwrap();
        // The wrist camera: roughly 20 cm behind the blade centre and a few cm above the ball.
        assert!((150.0..300.0).contains(&cam.back_mm), "{cam:?}");
        assert!((25.0..80.0).contains(&cam.height_mm), "{cam:?}");
        for (p, h) in [((0.0, 0.0), 0.0), ((10.0, -20.0), 5.0), ((-15.0, 20.0), 10.0)] {
            let (apparent, area) = cam.appearance(Vector2::new(p.0, p.1), h, 1700.0);
            assert!((cam.ball_height_mm(apparent, area, 1700.0) - h).abs() < 1e-6, "{p:?} lifted {h}");
        }
        // A ball lying on the far side is smaller than at the centre; lifting it makes it look further away.
        assert!(cam.area_on_blade(Vector2::new(0.0, 40.0), 1700.0) < 1700.0);
        assert!(cam.appearance(Vector2::zeros(), 5.0, 1700.0).0.y > 10.0);
    }

    #[test]
    fn homography_round_trips_calibration_points() {
        // A synthetic perspective map.
        let truth = Homography(Matrix3::new(0.4, 0.05, -130.0, -0.02, 0.9, -150.0, 0.0001, 0.002, 1.0));
        let px: Vec<Vector2<f64>> = [(320.0, 240.0), (420.0, 245.0), (220.0, 238.0), (318.0, 150.0), (322.0, 330.0)]
            .iter()
            .map(|&(x, y)| Vector2::new(x, y))
            .collect();
        let mm: Vec<Vector2<f64>> = px.iter().map(|p| truth.apply(*p)).collect();
        let h = Homography::fit(&px, &mm).unwrap();
        for (p, m) in px.iter().zip(&mm) {
            assert!((h.apply(*p) - m).norm() < 1e-6);
        }
        let probe = Vector2::new(300.0, 200.0);
        assert!((h.apply(probe) - truth.apply(probe)).norm() < 1e-3);
    }

    #[test]
    fn alpha_beta_tracks_a_ramp() {
        let mut f = AlphaBeta::new(0.6, 0.2);
        for i in 0..60 {
            let t = i as f64 / 30.0;
            f.update(Vector2::new(50.0 * t, -20.0 * t), 1.0 / 30.0, Vector2::zeros());
        }
        assert!((f.vel - Vector2::new(50.0, -20.0)).norm() < 1.0, "{:?}", f.vel);
    }
}
