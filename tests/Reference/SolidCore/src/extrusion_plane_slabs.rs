use solidcore::{
    Kernel, Vec2, Vec3,
    curve::curve::Curve,
    geom::extent2d::Extent2d,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as NlCurve, math::{CPoint, NOW}},
    surface::{plane::Plane, surf_of_extrusion::SurfOfExtrusion},
};

pub(super) fn run() {
    let k = Kernel::default();
    let folded = [(0., 0., 0.), (1., 1., 0.), (2., 0.5, 0.)];
    let rational = [(0., 0., 0.), (1., 2., 0.), (2., 0., 0.)];
    let two_ranges = [(0., 0., 0.), (1., 0.7, 0.), (2., 0.5, 1.), (1., 0.4, 0.), (0., 1., 0.)];
    let s = std::f64::consts::FRAC_1_SQRT_2;
    for (name, points, rational, short, rotate) in [
        ("folded", folded.as_slice(), false, false, false),
        ("rational", rational.as_slice(), true, false, false),
        ("overlap", two_ranges.as_slice(), false, false, false),
        ("rotated-window", folded.as_slice(), false, false, true),
        ("short-sweep", folded.as_slice(), false, true, false),
    ] {
        let (profile, end) = make_profile(points, rational.then_some(0.5));
        let sweep = SurfOfExtrusion::create_canonical(&k, profile, Vec3::X).unwrap();
        let domain = if short { Extent2d::from_bounds(0., 0., end, 1.) }
            else { Extent2d::from_bounds(0., -8., end, 8.) };
        let (x, y, clip) = if rotate {
            (Vec3::new(s, s, 0.), Vec3::new(-s, s, 0.), Extent2d::from_bounds(-1., -1., 1., 1.))
        } else {
            (Vec3::X, Vec3::Y, Extent2d::from_bounds(-5., -5., 5., 5.))
        };
        report(&k, name, &sweep, &domain, x, y, &clip);
    }
}

pub(super) fn run_monotone() {
    let k = Kernel::default();
    let arc = [(1., 0., 0.), (1., 1., 0.), (0., 1., 0.)];
    let reverse_arc = [arc[2], arc[1], arc[0]];
    let short_flat = [(0., 0., 0.), (1., 0., 0.), (1., 0.5, 0.), (2., 0.5, 0.)];
    let long_flat = [(0., 0., 0.), (1., 0., 0.), (1., 3., 0.), (2., 3., 0.)];
    let islands = [(0., 0., 0.), (3., 1., 0.), (0., 2., 0.)];
    let mixed = [(0., 0., 0.), (1., 0., 0.), (1., 0., 1.), (2., 0., -1.)];
    let outer = Extent2d::from_bounds(-5., -5., 5., 5.);
    let diag = std::f64::consts::FRAC_1_SQRT_2;
    for (name, points, weighted, direction, height, x, y, clip) in [
        ("rational-caps", arc.as_slice(), true, Vec3::X, 2., Vec3::X, Vec3::Y, outer.clone()),
        ("rational-clipped", arc.as_slice(), true, Vec3::X, 2., Vec3::X, Vec3::Y, Extent2d::from_bounds(0.5, 0.15, 2.8, 0.95)),
        ("reversed-rotated", reverse_arc.as_slice(), true, Vec3::X, 2., Vec3::new(diag, diag, 0.), Vec3::new(-diag, diag, 0.),
            Extent2d::from_bounds(0.2, -1.3, 1.7, 0.2)),
        ("short-flat", short_flat.as_slice(), false, Vec3::Y, 1., Vec3::X, Vec3::Y, outer.clone()),
        ("long-flat", long_flat.as_slice(), false, Vec3::Y, 1., Vec3::X, Vec3::Y, outer.clone()),
        ("disconnected-window", islands.as_slice(), false, Vec3::X, 0.5, Vec3::X, Vec3::Y, Extent2d::from_bounds(-1., -1., 1., 3.)),
        ("mixed-contact", mixed.as_slice(), false, Vec3::Y, 1., Vec3::X, Vec3::Y, outer.clone()),
    ] {
        let (profile, end) = make_profile(points, weighted.then_some(diag));
        let sweep = SurfOfExtrusion::create_canonical(&k, profile, direction).unwrap();
        let domain = Extent2d::from_bounds(0., 0., end, height);
        report(&k, name, &sweep, &domain, x, y, &clip);
    }
    for (name, scale) in [("offset-small", 1e-3), ("offset-unit", 1.), ("offset-large", 1e3)] {
        let d = 1e-12 * scale;
        let points = [(0., 0., d), (scale, 0., d), (2. * scale, 0., d)];
        let (profile, end) = make_profile(&points, Some(0.5));
        let sweep = SurfOfExtrusion::create_canonical(&k, profile, Vec3::Y * scale).unwrap();
        let domain = Extent2d::from_bounds(0., -1., end, 1.);
        let clip = Extent2d::from_bounds(0.5 * scale, -0.5 * scale, 1.5 * scale, 0.5 * scale);
        report(&k, name, &sweep, &domain, Vec3::X, Vec3::Y, &clip);
    }
    let (sin, cos) = std::f64::consts::FRAC_PI_6.sin_cos();
    let y = |x, across| (across + sin * x) / cos;
    let a = (5e-4, y(5e-4, 1e-10), 0.);
    let c = (6e-4, y(6e-4, -2e-4), 0.);
    let b = (3e-4, y(3e-4, -1e-4), 0.);
    let (profile, end) = make_profile(&[a, c, b, (b.0, b.1, 1e5)], None);
    let sweep = SurfOfExtrusion::create_canonical(&k, profile, Vec3::new(cos, sin, 0.)).unwrap();
    let domain = Extent2d::from_bounds(0., -1., end, 1.);
    let clip = Extent2d::from_bounds(0., 0., 1e-3, 1e-3);
    report(&k, "short-edge", &sweep, &domain, Vec3::X, Vec3::Y, &clip);
}

fn make_profile(points: &[(f64, f64, f64)], middle_weight: Option<f64>) -> (Curve, f64) {
    let controls = points.iter().enumerate().map(|(i, &(x, y, z))| match middle_weight {
        Some(w) if i == 1 => CPoint::new(w * x, w * y, w * z, w),
        Some(_) => CPoint::new(x, y, z, 1.),
        None => CPoint::new(x, y, z, NOW),
    }).collect();
    let end = if middle_weight.is_some() { 1. } else { (points.len() - 1) as f64 };
    let (degree, knots) = if middle_weight.is_some() {
        (2, vec![0., 0., 0., 1., 1., 1.])
    } else {
        (1, std::iter::once(0.).chain((0..points.len()).map(|i| i as f64))
            .chain(std::iter::once(end)).collect())
    };
    let profile = Curve::from(BSplineCurve::from_nurb(NlCurve::new(controls, degree, knots).unwrap(), 3, false));
    (profile, end)
}

fn report(k: &Kernel, name: &str, sweep: &SurfOfExtrusion, domain: &Extent2d,
    x: Vec3, y: Vec3, clip: &Extent2d) {
    let mut plane = Plane::new(Vec3::ZERO, x, y, Vec2::new(1., 1.), clip);
    plane.make_nurb().unwrap();
    let cut = sweep.intersect_with_plane(k, domain, &plane, clip, None).unwrap();
    print!("{name}\t{}\t{}", u8::from(cut.needs_more_intersections), cut.curves_3d.len());
    for (curve, kind) in cut.curves_3d.iter().zip(cut.curve_types) {
        print!("\t{}", kind as u8);
        let t = curve.natural_interval();
        for u in [t.min(), t.mid(), t.max()] {
            let point = curve.evaluate_point(k, u).unwrap();
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
        }
    }
    println!();
}
