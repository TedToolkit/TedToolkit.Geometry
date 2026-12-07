use solidcore::{
    Kernel, Vec2, Vec3,
    curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}},
    geom::{extent1d::Extent1d, extent2d::Extent2d},
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as NlCurve, math::{CPoint, NOW}},
    surface::{plane::Plane, surf_of_extrusion::SurfOfExtrusion},
};

pub(super) fn run() {
    let kernel = Kernel::default();
    let vertical = Extent2d::from_bounds(-3., 0.25, 3., 1.5);
    let horizontal = Extent2d::from_bounds(-8., -8., 8., 8.);
    for case in 0..8 {
        let [start, end] = if case == 5 { [0., 1.] } else { [0., 360.] };
        let curve = if case == 5 {
            let controls = vec![CPoint::new(0., 0., 0., NOW), CPoint::new(2., 0., 0., NOW)];
            Curve::from(BSplineCurve::from_nurb(NlCurve::new(controls, 1, vec![0., 0., 1., 1.]).unwrap(), 3, false))
        } else {
            let (a, b) = if case == 1 { (4., 1.) } else { (2., 2.) };
            Curve::from(Ellipse::new(&kernel, Vec3::ZERO, Vec3::X, Vec3::Y,
                Extent1d::from_min_max(start, end), a, b, &EllipseOptions::default()).unwrap())
        };
        let sweep = match case {
            1 => Vec3::new(0.5, 0.25, 1.),
            5 => Vec3::Y,
            _ => Vec3::Z,
        };
        let origin = curve.evaluate_step_point(&kernel, start).unwrap();
        let mut extrusion = SurfOfExtrusion::new(&kernel, curve, origin, sweep, Extent2d::from_bounds(start, 0., end, 3.), false).unwrap();
        extrusion.make_nurb(&kernel).unwrap();
        let (anchor, x, y, clip) = match case {
            0 => (Vec3::Z, Vec3::X, Vec3::Y, horizontal),
            1 => (2. * Vec3::Z, Vec3::X, Vec3::Y, horizontal),
            2 => (Vec3::ZERO, Vec3::Y, Vec3::Z, vertical),
            3 => (2. * Vec3::X, Vec3::Y, Vec3::Z, vertical),
            4 => (3. * Vec3::X, Vec3::Y, Vec3::Z, vertical),
            5 => (Vec3::ZERO, Vec3::X, Vec3::Y, Extent2d::from_bounds(0.5, 0.4, 1.5, 2.6)),
            6 => (1.5 * Vec3::Z, Vec3::new(1., 0., 0.25).unitize().unwrap(), Vec3::Y, horizontal),
            _ => (Vec3::ZERO, Vec3::Y, Vec3::Z, Extent2d::from_bounds(1.5, 3., 2.5, 4.)),
        };
        let mut plane = Plane::new(anchor, x, y, Vec2::new(1., 1.), &clip);
        plane.make_nurb().unwrap();
        let result = extrusion.intersect_with_plane(&kernel, &extrusion.base().natural_uv_domain(), &plane, &clip, Some(1e-6))
            .unwrap_or_else(|err| panic!("extrusion plane section {case}: {err:?}"));
        let mut row = vec![f64::from(result.needs_more_intersections), result.curves_3d.len() as f64];
        for (curve, kind) in result.curves_3d.iter().zip(result.curve_types) {
            row.push(kind as u8 as f64);
            let interval = curve.natural_interval();
            for t in [0., 0.37, 1.] {
                let p = curve.evaluate_point(&kernel, interval.evaluate(t)).unwrap();
                row.extend([p.x, p.y, p.z]);
            }
        }
        super::row(&format!("extrusion-plane-section-{case}"), row);
    }
}
