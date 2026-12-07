use solidcore::curve::curve::{Curve, p9::CurveSolveOptions};
use solidcore::curve::{ellipse::{Ellipse, EllipseOptions}, hermite_curve::HermiteCurve};
use solidcore::error::SolidError;
use solidcore::geom::{
    extent1d::Extent1d, global_solver::{SolutionRequested, SolverOperation},
    solution_array::{ObjectKind, SolutionObject},
};
use solidcore::kernel::Kernel;
use solidcore::math::Vec3;
use solidcore::nurbs::{b_spline_curve::BSplineCurve, math::{CPoint, NOW}};

#[derive(Clone, Copy, PartialEq)]
struct Handle;

impl SolutionObject for Handle {
    fn kind(&self) -> ObjectKind { ObjectKind::Curve }
}

pub(super) fn run() {
    let a = segment([-1., 0., -2.], [1., 0., 2.]);
    let b = segment([-0.5, 0.5, 1.], [0.5, 0.5, 3.]);
    let asym = segment([-0.4, 0.5, 1.], [0.6, 0.5, 3.]);
    let near = segment([-0.5, 0.5, 1.], [0.5 + 4. * f64::EPSILON, 0.5, 3.]);
    let full = extent(0., 1.);
    for (name, other, tolerance, target) in [
        ("equal", &b, 1e-8, None), ("equal-zero", &b, 0., None),
        ("narrow", &asym, 0.01, None), ("wide", &asym, 0.25, None),
        ("cutoff-one", &asym, 0.25, Some(1.8)), ("cutoff-empty", &asym, 0.25, Some(2.)),
        ("cutoff-two", &asym, 0.25, Some(1.)), ("rounded-refusal", &near, 0., None),
        ("rounded-band", &near, 1e-8, None),
    ] {
        capture(name, [&a, other], [full; 2], Vec3::Z, tolerance, target);
    }

    let up = segment([0., 0., -1.], [0., 0., 1.]);
    let next_up = segment([1., 0., -1.], [1., 0., 1.]);
    capture("continuous", [&up, &next_up], [full; 2], Vec3::Z, 1e-8, None);
    let x = segment([0., 0., 0.], [1., 0., 0.]);
    capture("deduplicate", [&x, &x], [extent(0.3, 0.30001); 2], Vec3::Z, 1e-8, None);
    let poly = spline(1, &[[0., 0., 0., NOW], [1., 1., 0., NOW], [2., 0., 1., NOW]], &[0., 0., 0.5, 1., 1.]);
    capture("clipped", [&poly, &a], [extent(0.1, 0.4), extent(0.2, 0.8)], Vec3::Z, 0.3, None);

    let rational = spline(2, &[
        [11.842545634155265, 7.344713691606567, 5.46251826429733, 1.],
        [6.776096256477461, 10.257732173030126, 5.881478943491939, 0.829018189211171],
        [1.8974778199934033, 11.021078891759203, 6.655645433105123, 1.],
    ], &[0., 0., 0., 1., 1., 1.]);
    capture("rational", [&rational, &rational], [
        extent(0.11409671825899509, 0.43561427937496744),
        extent(0.03474215986040488, 0.4670833692125368),
    ], Vec3::Z, 1e-4, None);
    let monotone = spline(2, &[[0., 0., 0., NOW], [0.5, 5., 0., NOW], [1., 12., 0., NOW]], &[0., 0., 0., 1., 1., 1.]);
    let oblique = Vec3::new(0.6, 0., 0.8);
    capture("oblique", [&monotone, &monotone], [full; 2], oblique, 0., None);
    let turning = spline(2, &[[0., 0., 0., NOW], [0.5, 1., 0., NOW], [1., 0., 0., NOW]], &[0., 0., 0., 1., 1., 1.]);
    capture("turning", [&turning, &turning], [full; 2], Vec3::Z, 1e-4, None);
    run_single();
    run_ellipses();
}

fn run_ellipses() {
    let k = Kernel::default();
    let ellipse = |origin, start, end, a, b| Curve::from(Ellipse::new(&k, origin, Vec3::X, Vec3::Y,
        extent(start, end), a, b, &EllipseOptions::default()).unwrap());
    let original = ellipse(Vec3::new(1.9892188469923955, -3.246996295465655, -3.4858186076942532),
        -90., 101.59684508222117, 4.723327346620286, 2.505285780586296);
    let authored = extent(-12.067776972579878, 65.71806952381752);
    capture_requested("certified-ellipse-all", "original", [&original; 2], [authored; 2],
        Vec3::Z, 1e-5, None, SolutionRequested::All);
    for (name, normal, tolerance, target) in [
        ("excluded", Vec3::Z, 1e-5, Some(7.327472493603755)),
        ("edge-on", Vec3::X, 1e-5, None),
    ] {
        capture_requested("certified-ellipse-all", name, [&original; 2], [authored; 2],
            normal, tolerance, target, SolutionRequested::All);
    }
    let short = ellipse(Vec3::ZERO, 13., 59., 4., 2.);
    let antipodal = ellipse(Vec3::ZERO, -27., 208., 5., 2.);
    let ambiguous = ellipse(Vec3::ZERO, 0., 180., 4., 2.);
    let circular = ellipse(Vec3::ZERO, 13., 59., 2.5, 2.);
    for (name, curve, normal) in [
        ("corners", &short, Vec3::Z), ("interior", &antipodal, Vec3::Z),
        ("interior-oblique", &antipodal, Vec3::new(0.6, 0., 0.8)),
        ("interior-rotated", &antipodal, Vec3::new(0.36, 0.48, 0.8)),
        ("stationary-end", &ambiguous, Vec3::Z), ("projected-circle", &circular, Vec3::new(0.6, 0., 0.8)),
    ] {
        capture_requested("certified-ellipse-all", name, [curve; 2], [curve.natural_interval(); 2],
            normal, 1e-5, None, SolutionRequested::All);
    }
}

fn run_single() {
    let full = extent(0., 1.);
    let point = extent(0.25, 0.25);
    let a = segment([-1., 0., -2.], [1., 0., 2.]);
    let b = segment([-0.4, 0.5, 1.], [0.6, 0.5, 3.]);
    for (name, tolerance, target) in [
        ("affine", 0., None), ("affine-slack", 0.25, None), ("affine-excluded", 0.1, Some(2.)),
        ("affine-accepted", 0.1, Some(1.7)), ("affine-cutoff", 0., Some(2.81_f64.sqrt())),
    ] {
        capture_single(name, [&a, &b], [full; 2], Vec3::Z, tolerance, target);
    }
    capture_single("disjoint-domain", [&a, &b], [extent(2., 3.), full], Vec3::Z, 0., None);

    let up = segment([0., 0., -1.], [0., 0., 1.]);
    let y = segment([1., 0., -1.], [1., 0., 1.]);
    capture_single("collapsed", [&up, &y], [full; 2], Vec3::Z, 0., None);

    let quadratic = |points: [[f64; 4]; 3]| spline(2, &points, &[0., 0., 0., 1., 1., 1.]);
    let inside = quadratic([[0., 0.5, 0., NOW], [0., 3.5, 0., NOW], [0., 0.5, 0., NOW]]);
    let opposite = quadratic([[0., -0.5, 0., NOW], [0., -1.5, 0., NOW], [0., -0.5, 0., NOW]]);
    capture_single("interior", [&inside, &up], [full, point], Vec3::Z, 0., None);
    capture_single("two-interiors", [&inside, &opposite], [full; 2], Vec3::Z, 0., None);
    let non_dyadic = quadratic([[0., 2.8631, 0., NOW], [0., 3.2331, 0., NOW], [0., 2.6031, 0., NOW]]);
    capture_single("non-dyadic", [&non_dyadic, &up], [extent(0.1, 0.8), point], Vec3::Z, 1e-3, None);
    let chain = spline(1, &[[-0.1, 0.5, 1., NOW], [0., 3., 2., NOW], [0.2, 0.75, 3., NOW]],
        &[0., 0., 0.5, 1., 1.]);
    capture_single("knot", [&chain, &up], [extent(0.1, 0.95), point], Vec3::Z, 0., None);

    let w = std::f64::consts::FRAC_1_SQRT_2;
    let arc = quadratic([[1., 0., 0., 1.], [w, w, 0., w], [0., 1., 0., 1.]]);
    let outside = segment([-1., -1., -2.], [-1., -1., 2.]);
    capture_single("rational-interior", [&arc, &outside], [full, point], Vec3::Z, 0., None);

    let hermite = Curve::from(HermiteCurve::new(Vec3::new(0., 0.5, 0.), Vec3::new(0., 6., 0.),
        Vec3::new(0., 0.5, 0.), Vec3::new(0., -6., 0.), 3));
    capture_single("hermite", [&hermite, &up], [full, point], Vec3::Z, 0., None);
    let increasing = Curve::from(HermiteCurve::new(Vec3::new(0., 1., 0.), Vec3::Y,
        Vec3::new(0., 3., 0.), Vec3::new(0., 3., 0.), 3));
    capture_single("hermite-boundary", [&increasing, &up], [full, point], Vec3::Z, 0., None);

    let ellipse = Curve::from(Ellipse::new(&Kernel::default(), Vec3::ZERO, Vec3::X, Vec3::Y,
        extent(0., 90.), 3., 2., &EllipseOptions::default()).unwrap());
    let beside = segment([4., -1., 0.], [4., -1., 2.]);
    capture_single("ellipse", [&ellipse, &beside], [ellipse.natural_interval(), point], Vec3::Z, 0., None);

    let nonclamped = spline(2, &[[0., 0., 0., NOW], [1., 1., 0., NOW], [2., 2., 0., NOW], [3., 2., 0., NOW]],
        &[0., 1., 2., 3., 4., 5., 6.]);
    capture_single("unclamped", [&nonclamped, &up], [extent(2.2, 3.8), point], Vec3::Z, 0., None);
}

fn extent(minimum: f64, maximum: f64) -> Extent1d {
    Extent1d::from_min_max(minimum, maximum)
}

fn segment(a: [f64; 3], b: [f64; 3]) -> Curve {
    Curve::from(BSplineCurve::create_line_segment(3, Vec3::from_array(a), Vec3::from_array(b)).unwrap())
}

fn spline(degree: usize, controls: &[[f64; 4]], knots: &[f64]) -> Curve {
    let points: Vec<_> = controls.iter().map(|p| CPoint::new(p[0], p[1], p[2], p[3])).collect();
    Curve::from(BSplineCurve::from_data(3, points.len() - 1, knots.len() - 1, degree, &points, knots).unwrap())
}

fn capture(name: &str, curves: [&Curve; 2], intervals: [Extent1d; 2], normal: Vec3, tolerance: f64, target: Option<f64>) {
    capture_requested("certified-projected-pair", name, curves, intervals, normal, tolerance, target, SolutionRequested::All);
}

fn capture_single(name: &str, curves: [&Curve; 2], intervals: [Extent1d; 2], normal: Vec3, tolerance: f64, target: Option<f64>) {
    capture_requested("certified-projected-single", name, curves, intervals, normal, tolerance, target, SolutionRequested::Single);
}

fn capture_requested(prefix: &str, name: &str, [a, b]: [&Curve; 2], [first, second]: [Extent1d; 2],
    normal: Vec3, tolerance: f64, target: Option<f64>, requested: SolutionRequested) {
    let kernel = Kernel::default();
    let normals = [normal];
    let options = CurveSolveOptions::<Handle> { opt_vectors: Some(&normals), target_distance: target, ..Default::default() };
    let result = a.global_curve_solve(&kernel, &first, b, &second, SolverOperation::ProjectedMaximize, tolerance,
        &options, requested);
    let row = match result {
        Err(SolidError::Unsupported { .. }) => vec![-1.],
        Err(error) => panic!("{name}: {error}"),
        Ok(result) => {
            let mut ordered: Vec<_> = result.as_slice().iter().map(|answer| {
                (answer.start.solution_value, answer.start.parameters[0], answer.start.parameters[1])
            }).collect();
            ordered.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.total_cmp(&b.1)).then(a.2.total_cmp(&b.2)));
            let mut row = vec![ordered.len() as f64];
            for (distance, s, t) in ordered {
                let p = a.evaluate_point(&kernel, s).unwrap();
                let q = b.evaluate_point(&kernel, t).unwrap();
                row.extend([s, t, distance, p.x, p.y, p.z, q.x, q.y, q.z]);
            }
            row
        }
    };
    super::row(&format!("{prefix}-{name}"), row);
}
