// Replays WR-646's straight-edge law on an equivalent edge of a 20 mm cube.
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    use super::linear_radius_rounds::{round_box_with_knots, round_box_with_law};

    super::linear_radius_rounds::round_box("wr646", 20., 20., 20., &[6., 6., 1., 1.])?;
    super::linear_radius_rounds::round_box("reverse", 20., 20., 20., &[1., 1., 6., 6.])?;
    round_box_with_knots("nonuniform", [28., 16., 17.], &[2., 2., 2.7, 3.8, 2.3, 1.4, 1.4],
        3, &[0., 0.32, 0.7, 1.], &[4, 1, 2, 4])?;
    round_box_with_knots("equal-ends", [28., 16., 17.], &[2., 2., 2.45, 3., 2.75, 2., 2.],
        3, &[0., 0.27, 0.58, 0.81, 1.], &[4, 1, 1, 1, 4])?;
    super::linear_radius_rounds::round_box("sloped", 28., 16., 17., &[1.2, 1.7, 2.1, 3.2])?;
    round_box_with_knots("sloped-spline", [28., 16., 17.], &[1.5, 1.75, 2.4, 3.2, 2.3, 1.8, 1.7],
        3, &[0., 0.32, 0.7, 1.], &[4, 1, 2, 4])?;
    round_box_with_law("cubic-rational", [28., 16., 17.], &[1.2, 1.7, 2.1, 3.2],
        3, &[0., 1.], &[4, 4], Some(&[1., 0.94, 1.07, 1.]))?;
    round_box_with_law("quartic-rational", [28., 16., 17.], &[1.3, 1.45, 1.6, 1.75, 1.9],
        4, &[0., 1.], &[5, 5], Some(&[1., 0.98, 1.02, 0.995, 1.]))
}
