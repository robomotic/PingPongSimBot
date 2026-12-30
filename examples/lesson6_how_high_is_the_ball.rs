//! Lesson 6: how high is the ball? One camera, no depth sensor.
//!
//!     cargo run --example lesson6_how_high_is_the_ball
//!
//! Lesson 2 turned pixels into millimetres *on the blade*. That only works for a ball lying on the blade. Lift it
//! and two things happen in the picture:
//!
//! 1. It seems to move to the **far side**. The camera looks across the blade at a shallow angle, so "higher"
//!    and "further away" land on the same pixels.
//! 2. It does **not** get smaller, as a ball that really rolled to the far side would. It is in fact a little
//!    closer to the camera.
//!
//! So: compare the ball's size with the size a ball lying at that spot would have. If it looks `R` times bigger
//! in area, similar triangles give
//!
//!     height = camera_height * (1 - 1 / sqrt(R))
//!
//! The camera's own position comes from the camera map of lesson 2, with no ruler (`CameraGeometry`).

use nalgebra::Vector2;
use paddle_balance::config::Config;
use paddle_balance::estimator::{CameraGeometry, Homography};

fn main() {
    let cfg = Config::example();
    let map = Homography::from_row_major(&cfg.camera.homography.expect("the example config has a camera map"));
    let cam = CameraGeometry::from_homography(&map).expect("a camera looking across the blade");
    let area_at_centre = cfg.camera.ball_area_centre.expect("the example config has the ball's size");

    println!("From the camera map alone:");
    println!("   the camera is {:.0} mm behind the blade centre and {:.0} mm above the ball's centre", cam.back_mm, cam.height_mm);
    println!("   a ball at the centre covers {area_at_centre:.0} pixels; at the far mark (+40 mm) {:.0}, at the near mark (-40 mm) {:.0}",
        cam.area_on_blade(Vector2::new(0.0, 40.0), area_at_centre),
        cam.area_on_blade(Vector2::new(0.0, -40.0), area_at_centre));

    println!("\nLift a ball that is at the blade centre:");
    println!("   lifted    seems to be at    covers     a ball lying there    R      height from R");
    for lifted in [0.0, 2.0, 5.0, 10.0, 15.0] {
        let (seems, area) = cam.appearance(Vector2::zeros(), lifted, area_at_centre);
        let lying = cam.area_on_blade(seems, area_at_centre);
        println!(
            "   {lifted:>4.0} mm   y = {:>+6.1} mm     {area:>5.0} px   {lying:>8.0} px          {:>4.2}   {:>5.1} mm{}",
            seems.y,
            area / lying,
            cam.ball_height_mm(seems, area, area_at_centre),
            if seems.y > cfg.camera.roi_radius_mm { "   (outside the search area)" } else { "" }
        );
    }

    println!("\nHow good is it? The blob's area is never exact. If the area is off by 10 %:");
    for lifted in [0.0, 5.0] {
        let (seems, area) = cam.appearance(Vector2::zeros(), lifted, area_at_centre);
        println!(
            "   ball really {lifted:.0} mm up: the estimate says {:+.1} to {:+.1} mm",
            cam.ball_height_mm(seems, area * 0.9, area_at_centre),
            cam.ball_height_mm(seems, area * 1.1, area_at_centre)
        );
    }
    println!("\nOn the real arm's logs the estimate is steady to about 1 mm for a still ball, and wanders by several");
    println!("millimetres while the ball rolls. Good enough to tell \"lying on the blade\" from \"still in the hand\".");
    println!("And a ball more than about a centimetre up leaves the area the detector searches: to follow a ball");
    println!("through the air, the detector would have to search the whole picture.");
    println!("\nIn the app: cargo run -- --sim, Calibrate (Space, Enter), then Camera: u and o lift and lower the ball.");
}
