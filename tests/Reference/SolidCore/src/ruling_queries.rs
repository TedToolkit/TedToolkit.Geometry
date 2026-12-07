use std::error::Error;

use solidcore::Vec3;
use solidcore::eval::CurveEval;
use solidcore::eval::geometry::{Curve, Frame};
use solidcore::eval::ruling::{AngleCrossing, angle_crossing};

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let origin = Vec3::new(1., 1., 0.);
    let circle = CurveEval::new(&Curve::Circle {
        frame: Frame { origin: [1., 1., 3.], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] },
        radius: 2.,
    })?;
    for (key, range, angle) in [
        ("cross", [0.2, 1.4], 1.),
        ("start", [0., 1.], 0.),
        ("end", [-0.5, 0.], 0.),
        ("near", [0.2, 0.9], 1.),
        ("opposite", [3.5, 4.5], 1.),
        ("wrapped", [5.9, 6.5], 0.1),
    ] {
        emit(key, angle_crossing(&circle, origin, Vec3::X, Vec3::Y, range, angle));
    }
    let decreasing = CurveEval::new(&Curve::Line { start: [2., 1., 0.], end: [2., -1., 0.] })?;
    emit("reverse", angle_crossing(&decreasing, Vec3::ZERO, Vec3::X, Vec3::Y, [0., 1.], 0.));

    let w = std::f64::consts::FRAC_1_SQRT_2;
    let rational = CurveEval::new(&Curve::RationalSpline {
        knots: vec![-2., -2., -2., 3., 3., 3.],
        homogeneous: vec![[1., 0., 0., 1.], [w, w, 0., w], [0., 1., 0., 1.]],
    })?;
    emit("rational", angle_crossing(&rational, Vec3::ZERO, Vec3::X, Vec3::Y, [-2., 3.], 0.6));
    let pole = CurveEval::new(&Curve::RationalSpline {
        knots: vec![0., 0., 1., 1.],
        homogeneous: vec![[1., -1., 0., 1.], [-1., -1., 0., -1.]],
    })?;
    emit("pole", angle_crossing(&pole, Vec3::ZERO, Vec3::X, Vec3::Y, [0., 1.], 0.));
    Ok(())
}

fn emit(key: &str, result: Option<AngleCrossing>) {
    let row = match result {
        Some(AngleCrossing::At { point, t }) => vec![1., t, point.x, point.y, point.z],
        Some(AngleCrossing::Nearer { point, t }) => vec![0., t, point.x, point.y, point.z],
        None => vec![-1.],
    };
    print_row(&format!("curve-ruling-{key}"), row);
}
