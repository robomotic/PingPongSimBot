//! Lesson 2: from camera pixels to millimetres on the blade.
//!
//!     cargo run --example lesson2_pixels_to_millimetres
//!
//! The camera sits on the wrist and looks at the blade at a slant. So one pixel is not a fixed distance:
//! far away, a millimetre covers fewer pixels than close by. The controller needs millimetres.
//!
//! The fix is a **homography**: a 3x3 matrix that maps any pixel to its point on the (flat) blade. Four pairs of
//! "this pixel is that point" are enough to compute it; we use five and get an error estimate for free.
//! On the robot you get the pairs by putting the ball on 5 pen marks (Calibrate screen). Here the pixel positions
//! come from the real arm's calibration, rounded to 0.1 pixel.

use nalgebra::Vector2;
use paddle_balance::estimator::Homography;

fn main() -> anyhow::Result<()> {
    // Where the ball was put (mm from the blade centre; x = sideways, y = away from the handle) ...
    let marks_mm = [(0.0, 0.0), (40.0, 0.0), (-40.0, 0.0), (0.0, 40.0), (0.0, -40.0)];
    // ... and where the camera saw it (pixels in the 640x480 picture).
    let seen_px = [(299.3, 148.7), (420.0, 150.9), (178.1, 146.5), (301.0, 127.0), (296.8, 179.9)];

    let mm: Vec<_> = marks_mm.iter().map(|&(x, y)| Vector2::new(x, y)).collect();
    let px: Vec<_> = seen_px.iter().map(|&(x, y)| Vector2::new(x, y)).collect();
    let map = Homography::fit(&px, &mm)?;

    println!("mark on the blade (mm)   seen at (px)      map says (mm)     error");
    for (p, m) in px.iter().zip(&mm) {
        let got = map.apply(*p);
        println!(
            "   ({:+5.0}, {:+5.0})        ({:5.1}, {:5.1})   ({:+6.1}, {:+6.1})   {:.1} mm",
            m.x, m.y, p.x, p.y, got.x, got.y, (got - m).norm()
        );
    }

    // How many pixels is one millimetre? It depends on the direction and on where you are.
    let to_px = map.inverse().expect("the map can be inverted");
    let px_per_mm = |from: (f64, f64), to: (f64, f64)| {
        let (a, b) = (Vector2::new(from.0, from.1), Vector2::new(to.0, to.1));
        (to_px.apply(b) - to_px.apply(a)).norm() / (b - a).norm()
    };
    println!("\npixels per millimetre:");
    println!("   sideways, at the centre        {:.2}", px_per_mm((-5.0, 0.0), (5.0, 0.0)));
    println!("   near/far, at the centre        {:.2}", px_per_mm((0.0, -5.0), (0.0, 5.0)));
    println!("   near/far, at the far edge      {:.2}", px_per_mm((0.0, 45.0), (0.0, 55.0)));
    println!("   near/far, at the handle side   {:.2}", px_per_mm((0.0, -55.0), (0.0, -45.0)));
    println!("\nOne pixel of camera noise is ~0.3 mm sideways but well over 1 mm near/far.");
    println!("That is one reason why the ball wobbles more near/far than sideways on the real robot.");
    println!("\nNext: cargo run --example lesson3_balance_in_simulation");
    Ok(())
}
