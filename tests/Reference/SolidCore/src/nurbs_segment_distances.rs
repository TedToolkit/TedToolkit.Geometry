use std::error::Error;

use solidcore::Vec3;
use solidcore::nurbs::geom::{dist_perp_pt_line_seg, dist_perp_pt_line_seg_tol, dist_pt_line_seg, dist_pt_line_seg_tol};

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let start = Vec3::new(1., 2., 3.);
    let end = Vec3::new(5., 2., 3.);
    for (key, point) in [("inside", Vec3::new(2., 5., 7.)), ("before", Vec3::new(-2., 5., 7.)),
        ("after", Vec3::new(8., 5., 7.)), ("on-end", Vec3::new(5., 5., 7.))] {
        emit(key, dist_pt_line_seg(point, start, end)?, dist_perp_pt_line_seg(point, start, end)?);
    }
    let point = Vec3::new(3., 1., 0.);
    for (key, end, tolerance) in [
        ("short", Vec3::X, 1.1), ("equal-threshold", Vec3::X, 1.), ("point", Vec3::ZERO, 1e-7),
    ] {
        emit(key, dist_pt_line_seg_tol(point, Vec3::ZERO, end, tolerance)?,
            dist_perp_pt_line_seg_tol(point, Vec3::ZERO, end, tolerance)?);
    }
    print_row("nurbs-segment-distance-zero-threshold", [
        dist_pt_line_seg_tol(point, Vec3::ZERO, Vec3::ZERO, 0.).is_err(),
        dist_perp_pt_line_seg_tol(point, Vec3::ZERO, Vec3::ZERO, 0.).is_err(),
    ].map(|flag| f64::from(u8::from(flag))));
    Ok(())
}

fn emit(key: &str, distance: f64, perpendicular: Option<f64>) {
    print_row(&format!("nurbs-segment-distance-{key}"),
        [distance, f64::from(u8::from(perpendicular.is_some())), perpendicular.unwrap_or(0.)]);
}
