use std::error::Error;

use solidcore::math::Vec3;
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::crv_geom::{ITER_LIMIT, ToleranceKind};
use solidcore::nurbs::math::{CPoint, NOW};

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let quarter = Curve::new(vec![CPoint::new(1., 0., 0., 1.), CPoint::new(s, s, 0., s),
        CPoint::new(0., 1., 0., 1.)], 2, vec![0., 0., 0., 1., 1., 1.])?;
    let cubic = Curve::new(vec![CPoint::new(0., 0., 0., NOW), CPoint::new(1., 2., 0., NOW),
        CPoint::new(2., -1., 1., NOW), CPoint::new(3., 1., 0., NOW), CPoint::new(4., 0., 2., NOW)],
        3, vec![0., 0., 0., 0., 0.5, 1., 1., 1., 1.])?;
    let line = Curve::new(vec![CPoint::new(0., 0., 0., NOW), CPoint::new(3., 4., 0., NOW)],
        1, vec![0., 0., 1., 1.])?;
    let corner = Curve::new(vec![CPoint::new(0., 0., 0., NOW), CPoint::new(1., 0., 0., NOW),
        CPoint::new(1., 1., 0., NOW)], 1, vec![0., 0., 0.5, 1., 1.])?;
    let circle = Curve::new(vec![CPoint::new(1., 0., 0., 1.), CPoint::new(s, s, 0., s),
        CPoint::new(0., 1., 0., 1.), CPoint::new(-s, s, 0., s), CPoint::new(-1., 0., 0., 1.),
        CPoint::new(-s, -s, 0., s), CPoint::new(0., -1., 0., 1.), CPoint::new(s, -s, 0., s),
        CPoint::new(1., 0., 0., 1.)], 2, vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.])?;

    let (u, point) = quarter.closest_pt(Vec3::new(2., 2., 0.), 0.2, 1e-10, 1e-10)?;
    print_row("spline-geometry-closest", [u, point.x, point.y, point.z]);
    for (key, curve, target, seed, limit) in [
        ("spline-geometry-boundary", &cubic, Vec3::new(-5., 0., 0.), 0.5, ITER_LIMIT),
        ("spline-geometry-limited", &cubic, Vec3::new(2., 5., 0.), 0.5, 1),
        ("spline-geometry-empty", &cubic, Vec3::new(2., 5., 0.), 0.5, 0),
        ("spline-geometry-wrapped", &circle, Vec3::new(2., -0.3, 0.), 0.01, ITER_LIMIT),
        ("spline-geometry-knot-seed", &corner, Vec3::new(0.5, 0.75, 0.), 0.5, ITER_LIMIT),
    ] {
        let result = curve.closest_pt_search(target, seed, 1e-12, 1e-12, limit)?;
        let mut row = vec![f64::from(u8::from(result.error.is_none()))];
        if let Some((u, point)) = result.best {
            row.extend([u, point.x, point.y, point.z]);
        }
        print_row(key, row);
    }

    print_row("spline-geometry-lengths", [
        quarter.arc_length(0., 1., 1e-9, ToleranceKind::Absolute)?,
        quarter.arc_length(0.3, 0.3, 1e-9, ToleranceKind::Absolute)?,
        line.arc_length(0., 1., 1e-6, ToleranceKind::Relative)?,
        cubic.arc_length(0.21, 0.73, 1e-8, ToleranceKind::Absolute)?,
        cubic.arc_length(0., 1., 1e-8, ToleranceKind::Relative)?,
    ]);
    for (key, curve, tolerance, kind) in [
        ("spline-geometry-polyline-line", &corner, 0.1, ToleranceKind::Absolute),
        ("spline-geometry-polyline-arc", &quarter, 0.007, ToleranceKind::Absolute),
        ("spline-geometry-polyline-cubic", &cubic, 0.001, ToleranceKind::Absolute),
        ("spline-geometry-polyline-relative", &cubic, 0.0001, ToleranceKind::Relative),
    ] {
        let polyline = curve.approx_with_polyline(tolerance, kind)?;
        print_row(key, polyline.params.iter().zip(&polyline.points).flat_map(|(&t, p)| [t, p.x, p.y, p.z]));
    }
    Ok(())
}
