use solidcore::{
    Kernel, Vec3,
    curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}},
    geom::{extent1d::Extent1d, extent2d::Extent2d},
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as NlCurve, math::{CPoint, NOW}},
    surface::surf_of_extrusion::SurfOfExtrusion,
};

pub(super) fn run() {
    let kernel = Kernel::default();
    for case in 0..7 {
        let (first, second) = if case == 6 {
            (line(&kernel, Vec3::ZERO, 2. * Vec3::X, Vec3::Y, 2.),
             line(&kernel, Vec3::new(1., -1., -1.), Vec3::new(1., 3., -1.), Vec3::Z, 2.))
        } else {
            let (center, sweep, bottom, top, first_top) = match case {
                0 => (Vec3::new(2., 0., 0.5), Vec3::Z, 0.25, 2., 3.),
                1 => (Vec3::new(2., 0., 3.), -Vec3::Z, 0.5, 2., 2.),
                2 => (Vec3::new(2., 0., 1.), Vec3::Z, 0., 1., 1.),
                3 => (Vec3::new(2., 0., 4.), Vec3::Z, 0., 1., 3.),
                4 => (4. * Vec3::X, Vec3::Z, 0., 1., 3.),
                _ => (5. * Vec3::X, Vec3::Z, 0., 1., 3.),
            };
            let first_sweep = if case == 1 { 2. * Vec3::Z } else { Vec3::Z };
            (circle(&kernel, Vec3::ZERO, first_sweep, 0., first_top), circle(&kernel, center, sweep, bottom, top))
        };
        let result = first.intersect_with_surf_of_extrusion(&kernel, &second, Some(1e-6))
            .unwrap_or_else(|err| panic!("extrusion pair {case}: {err:?}"));
        let mut row = vec![f64::from(result.needs_more_intersections), result.curves_3d.len() as f64];
        for (curve, kind) in result.curves_3d.iter().zip(result.curve_types) {
            row.push(kind as u8 as f64);
            let interval = curve.natural_interval();
            for fraction in [0., 0.37, 1.] {
                let p = curve.evaluate_point(&kernel, interval.evaluate(fraction)).unwrap();
                row.extend([p.x, p.y, p.z]);
            }
        }
        super::row(&format!("extrusion-pair-section-{case}"), row);
    }
}

fn circle(kernel: &Kernel, center: Vec3, sweep: Vec3, min_v: f64, max_v: f64) -> SurfOfExtrusion {
    let generator = Curve::from(Ellipse::new(kernel, center, Vec3::X, Vec3::Y,
        Extent1d::from_min_max(0., 360.), 2., 2., &EllipseOptions::default()).unwrap());
    extrusion(kernel, generator, sweep, Extent2d::from_bounds(0., min_v, 360., max_v))
}

fn line(kernel: &Kernel, start: Vec3, end: Vec3, sweep: Vec3, max_v: f64) -> SurfOfExtrusion {
    let controls = vec![CPoint::new(start.x, start.y, start.z, NOW), CPoint::new(end.x, end.y, end.z, NOW)];
    let generator = Curve::from(BSplineCurve::from_nurb(NlCurve::new(controls, 1, vec![0., 0., 1., 1.]).unwrap(), 3, false));
    extrusion(kernel, generator, sweep, Extent2d::from_bounds(0., 0., 1., max_v))
}

fn extrusion(kernel: &Kernel, generator: Curve, sweep: Vec3, domain: Extent2d) -> SurfOfExtrusion {
    let origin = generator.evaluate_step_point(kernel, domain.min().x).unwrap();
    let mut surface = SurfOfExtrusion::new(kernel, generator, origin, sweep, domain, false).unwrap();
    surface.make_nurb(kernel).unwrap();
    surface
}
