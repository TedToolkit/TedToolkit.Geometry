use solidcore::{
    Kernel, Point2, Vec3,
    curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}},
    geom::{
        extent1d::Extent1d,
        extent2d::Extent2d,
        global_solver::{SolutionRequested, SolverOperation},
        solution_array::{ObjectKind, SolutionObject},
    },
    nurbs::{
        b_spline_curve::BSplineCurve,
        b_spline_surface::LocationType,
        crv_basic::Curve as NlCurve,
        math::CPoint,
    },
    surface::surf_of_extrusion::SurfOfExtrusion,
};

#[derive(Clone, Copy, PartialEq)]
struct QueryHandle;

impl SolutionObject for QueryHandle {
    fn kind(&self) -> ObjectKind { ObjectKind::Surface }
}

pub(super) fn run() {
    let kernel = Kernel::default();
    for case in 0..5 {
        let (start, end, a, b, target) = match case {
            0 => (0., 360., 2., 2., Vec3::new(3., 4., 0.7)),
            1 => (0., 360., 2., 2., Vec3::new(-4., 3., 3.)),
            2 => (-40., 80., 4., 1., Vec3::new(0., -3., 4.)),
            3 => (20., 325., 4., 1., Vec3::new(0.5, 0.7, 0.4)),
            _ => (0., 1., 0., 0., Vec3::new(1.0, 0.75, 0.9)),
        };
        let curve = if case == 4 {
            let profile = NlCurve::new(vec![CPoint::new(0., 0., 0., 1.), CPoint::new(2., 2., 0., 2.),
                CPoint::new(8., 0., 0., 4.)], 2, vec![0., 0., 0., 1., 1., 1.]).unwrap();
            Curve::from(BSplineCurve::from_nurb(profile, 3, false))
        } else {
            make_ellipse(&kernel, start, end, a, b)
        };
        let origin = curve.evaluate_step_point(&kernel, start).unwrap();
        let sweep = if case == 1 { -2. * Vec3::Z } else { 2. * Vec3::Z };
        let mut extrusion = SurfOfExtrusion::new(&kernel, curve, origin, sweep,
            Extent2d::from_bounds(start, -0.5, end, 1.5), case == 1 || case == 4).unwrap();
        extrusion.make_nurb(&kernel).unwrap();
        let bounds = extrusion.base().natural_uv_domain();
        let hits = extrusion.drop_point_fast::<QueryHandle>(&kernel, &bounds, SolverOperation::Minimize,
            target, None, 1e-8, None, SolutionRequested::All, None)
            .unwrap_or_else(|err| panic!("extrusion drop {case}: {err:?}"));
        assert!(!hits.is_empty(), "extrusion drop {case} produced no witness");
        let mut row = vec![hits.len() as f64];
        for hit in hits.as_slice() {
            let uv = Point2::new(hit.start.parameters[0], hit.start.parameters[1]);
            let step = extrusion.convert_uv_from_nurbs_to_step(&kernel, uv).unwrap();
            let point = extrusion.base().evaluate_point(uv).unwrap();
            row.extend([step.x, step.y, point.x, point.y, point.z, point.distance(target)]);
        }
        super::row(&format!("extrusion-point-drop-{case}"), row);
    }
    for case in 0..3 {
        let curve = make_ellipse(&kernel, 0., 360., 2., 2.);
        let origin = curve.evaluate_step_point(&kernel, 0.).unwrap();
        let sweep = if case == 2 { Vec3::new(0.4, 0.6, 2.) } else { 2. * Vec3::Z };
        let bounds = Extent2d::from_bounds(0., -0.5, 360., 1.5);
        let mut extrusion = SurfOfExtrusion::new(&kernel, curve, origin, sweep, bounds, false).unwrap();
        extrusion.make_nurb(&kernel).unwrap();
        let angle = if case == 2 { 57. } else { 360. };
        let seeded = Point2::new(angle, 0.65);
        let exact = extrusion.evaluate_step(&kernel, seeded, 0, 0).unwrap()[0];
        let point = if case == 1 { exact + 0.1 * Vec3::X } else { exact };
        let outcome = extrusion.step_inversion(&kernel, &bounds, point, 1e-8, Some(seeded));
        let witness = match outcome {
            Ok((uv, location)) => [1., uv.x, uv.y, f64::from(location == LocationType::USeam)],
            Err(_) => [0.; 4],
        };
        super::row(&format!("extrusion-point-inversion-{case}"),
            [point.x, point.y, point.z].into_iter().chain(witness));
    }
}

fn make_ellipse(kernel: &Kernel, start: f64, end: f64, a: f64, b: f64) -> Curve {
    Curve::from(Ellipse::new(kernel, Vec3::ZERO, Vec3::X, Vec3::Y, Extent1d::from_min_max(start, end),
        a, b, &EllipseOptions::default()).unwrap())
}
