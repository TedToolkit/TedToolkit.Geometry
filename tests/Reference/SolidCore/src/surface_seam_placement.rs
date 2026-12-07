use solidcore::{Kernel, Point3, Vec3, curve::{curve::Curve, ellipse::Ellipse, line::Line},
    geom::{axis2_placement::Axis2Placement, extent1d::Extent1d},
    nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
    surface::{cone::Cone, sphere::Sphere, step_seam::{ClosedSeam, seam_into_widest_gap}, step_window::BoundaryEdge,
        surf_of_revolution::SurfOfRevolution, surface::{Surface, SurfaceKind}, torus::{Torus, TorusOptions}}};

fn line(start: Point3, end: Point3) -> Curve {
    Curve::from(Line::create_line_segment(3, start, end, None).unwrap())
}

fn circle(k: &Kernel, center: Point3, x: Vec3, y: Vec3, radius: f64) -> Curve {
    Curve::from(Ellipse::create_canonical_circle(k, &Axis2Placement::new(center, x, y), radius, None, None).unwrap())
}

fn edge(curve: &Curve, min: f64, max: f64, forward: bool) -> BoundaryEdge<'_> {
    BoundaryEdge { curve, interval: Extent1d::from_min_max(min, max), forward }
}

fn capture(k: &Kernel, key: &str, surface: &Surface, loops: &[Vec<BoundaryEdge<'_>>], point: Option<Point3>) {
    let placed = seam_into_widest_gap(k, surface, loops, &[], point, 1e-7).unwrap_or_else(|e| panic!("{key}: {e:?}"));
    let position = match placed.surface.kind() {
        SurfaceKind::Cone(cone) => cone.rev().position(),
        SurfaceKind::Sphere(sphere) => sphere.base().position(),
        SurfaceKind::Torus(torus) => torus.base().position(),
        SurfaceKind::SurfOfRevolution(revolution) => revolution.position(),
        _ => unreachable!(),
    };
    let encode = |seam: ClosedSeam| [seam.angle.map_or(-1., f64::to_radians), seam.gap.map_or(-1., |v| v.min().to_radians()),
        seam.gap.map_or(-1., |v| v.length().to_radians())];
    let axes = [position.x_axis(), position.y_axis(), position.z_axis()];
    super::row(&format!("surface-place-seam-{key}"), encode(placed.u).into_iter().chain([f64::from(placed.v.is_some())])
        .chain(placed.v.map_or([-1.; 3], encode)).chain(axes.into_iter().flat_map(|v| [v.x, v.y, v.z])));
}

pub(super) fn run() {
    let k = Kernel::default();
    let identity = Axis2Placement::IDENTITY;
    let cylinder = |frame: &Axis2Placement, radius| Surface::from(Cone::create_canonical_cylinder(&k, frame, radius).unwrap());
    for (key, frame) in [("cylinder-half", identity),
        ("cylinder-placed", Axis2Placement::new(Point3::new(1., 2., 3.), Vec3::new(0.6, 0.8, 0.), Vec3::Z))] {
        let (o, x, y, z) = (frame.origin(), frame.x_axis(), frame.y_axis(), frame.z_axis());
        let bottom = circle(&k, o, x, y, 2.);
        let top = circle(&k, o + 3. * z, x, y, 2.);
        let at0 = line(o + 2. * x, o + 2. * x + 3. * z);
        let at180 = line(o - 2. * x, o - 2. * x + 3. * z);
        let loops = vec![vec![edge(&bottom, 0., 90., true), edge(&bottom, 90., 180., true), edge(&at180, 0., 1., true),
            edge(&top, 90., 180., false), edge(&top, 0., 90., false), edge(&at0, 0., 1., false)]];
        capture(&k, key, &cylinder(&frame, 2.), &loops, None);
    }
    let level = |r, z| circle(&k, Point3::new(0., 0., z), Vec3::X, Vec3::Y, r);
    let bottom = level(5., 0.);
    let top = level(5., 3.);
    let band = vec![vec![edge(&bottom, 0., 360., true)], vec![edge(&top, 0., 360., false)]];
    capture(&k, "cylinder-band", &cylinder(&identity, 5.), &band, None);
    capture(&k, "cylinder-through", &cylinder(&identity, 5.), &band, Some(Point3::new(3., 4., 1.)));

    let oblique = Curve::from(Ellipse::create_canonical(&k,
        &Axis2Placement::new(Point3::ZERO, Vec3::new(1., 0., 1.), Vec3::Y), 2_f64.sqrt(), 1., None, None).unwrap());
    let bottom = level(1., -2.);
    let up = line(Point3::new(0., 1., -2.), Point3::new(0., 1., 0.));
    let down = line(Point3::new(0., -1., 0.), Point3::new(0., -1., -2.));
    capture(&k, "cylinder-oblique", &cylinder(&identity, 1.), &[vec![edge(&bottom, -90., 90., true), edge(&up, 0., 1., true),
        edge(&oblique, -90., 90., false), edge(&down, 0., 1., true)]], None);

    let points = [Point3::new(1., 0., 0.), Point3::new(1., 1., 0.), Point3::new(0., 1., 0.)];
    let quarter = Curve::from(BSplineCurve::create_canonical(&CanonicalData { dim: 3, degree: 2, control_points: &points,
        form: BSplineCurveForm::Unspecified, knot_multiplicities: &[3, 3], knots: &[0., 1.], knot_type: KnotType::Unspecified,
        weights: Some(&[1., std::f64::consts::FRAC_1_SQRT_2, 1.]), trim: None }).unwrap());
    let top = level(1., 1.);
    let up = line(Point3::new(0., 1., 0.), Point3::new(0., 1., 1.));
    let down = line(Point3::new(1., 0., 1.), Point3::new(1., 0., 0.));
    capture(&k, "cylinder-spline", &cylinder(&identity, 1.), &[vec![edge(&quarter, 0., 1., true), edge(&up, 0., 1., true),
        edge(&top, 0., 90., false), edge(&down, 0., 1., true)]], None);

    let cone = Surface::from(Cone::create_canonical_with_semi_angle(&k, &identity, 1., 30., None, false, false).unwrap());
    let apex = Point3::new(0., 0., -3_f64.sqrt());
    let up = line(apex, Point3::new(-1., 0., 0.));
    let down = line(Point3::new(0., 1., 0.), apex);
    let rim = level(1., 0.);
    capture(&k, "cone-apex", &cone, &[vec![edge(&up, 0., 1., true), edge(&rim, 90., 180., false), edge(&down, 0., 1., true)]], None);

    let sphere = Surface::from(Sphere::create_canonical(&k, &identity, 2.).unwrap());
    let rim = level(1., 3_f64.sqrt());
    let loops = vec![vec![edge(&rim, 0., 360., true)]];
    capture(&k, "sphere-cap", &sphere, &loops, None);
    capture(&k, "sphere-through", &sphere, &loops, Some(Point3::new(0., 1., 3_f64.sqrt())));
    capture(&k, "sphere-untrimmed", &sphere, &[], None);
    let at0 = circle(&k, Point3::ZERO, Vec3::X, Vec3::Z, 2.);
    let at90 = circle(&k, Point3::ZERO, Vec3::Y, Vec3::Z, 2.);
    capture(&k, "sphere-lune", &sphere, &[vec![edge(&at90, -90., 0., true), edge(&at90, 0., 90., true),
        edge(&at0, 0., 90., false), edge(&at0, -90., 0., false)]], None);

    let torus = Surface::from(Torus::create_canonical(&k, &identity, 3., 1., TorusOptions::default(), None).unwrap());
    let tube0 = circle(&k, Point3::new(3., 0., 0.), Vec3::X, Vec3::Z, 1.);
    let tube90 = circle(&k, Point3::new(0., 3., 0.), Vec3::Y, Vec3::Z, 1.);
    let tube180 = circle(&k, Point3::new(-3., 0., 0.), -Vec3::X, Vec3::Z, 1.);
    let outer = level(4., 0.);
    capture(&k, "torus-half", &torus, &[vec![edge(&outer, 0., 180., true), edge(&tube180, 0., 360., true),
        edge(&outer, 0., 180., false), edge(&tube0, 0., 360., false)]], None);
    let r = 3. + 3_f64.sqrt() / 2.;
    let low = level(r, -0.5);
    let high = level(r, 0.5);
    capture(&k, "torus-tube-gap", &torus, &[vec![edge(&low, 0., 360., true)], vec![edge(&high, 0., 360., false)]], None);
    let top = level(3., 1.);
    capture(&k, "torus-tube-through", &torus, &[vec![edge(&top, 0., 90., true), edge(&tube90, -270., 90., true),
        edge(&top, 0., 90., false), edge(&tube0, -270., 90., false)]], Some(Point3::new(3., 0., 1.)));

    let profile = line(Point3::new(2., 0., 0.), Point3::new(3., 0., 2.));
    let revolution = Surface::from(SurfOfRevolution::create_canonical(&k, profile.clone(), Point3::ZERO, Vec3::Z, false).unwrap());
    let other = line(Point3::new(-2., 0., 0.), Point3::new(-3., 0., 2.));
    let bottom = level(2., 0.);
    let top = level(3., 2.);
    capture(&k, "revolution-line", &revolution, &[vec![edge(&bottom, 0., 180., true), edge(&other, 0., 1., true),
        edge(&top, 0., 180., false), edge(&profile, 0., 1., false)]], None);

    let center = Point3::new(3., 0., 0.);
    let half = Curve::from(Ellipse::create_canonical_circle(&k, &Axis2Placement::new(center, Vec3::X, Vec3::Z), 1.,
        Some(&Extent1d::from_min_max(-90., 90.)), None).unwrap());
    let revolution = Surface::from(SurfOfRevolution::create_canonical(&k, half, Point3::ZERO, Vec3::Z, false).unwrap());
    let profile = circle(&k, center, Vec3::X, Vec3::Z, 1.);
    let along90 = circle(&k, Point3::new(0., 3., 0.), Vec3::Y, Vec3::Z, 1.);
    let bottom = level(3., -1.);
    let top = level(3., 1.);
    capture(&k, "revolution-arc", &revolution, &[vec![edge(&bottom, 0., 90., true), edge(&along90, -90., 90., true),
        edge(&top, 0., 90., false), edge(&profile, -90., 90., false)]], None);

    let unbounded = Curve::from(Line::create_canonical(Point3::new(2., 0., 0.), Vec3::new(1., 0., 2.)));
    let revolution = Surface::from(SurfOfRevolution::create_canonical(&k, unbounded, Point3::ZERO, Vec3::Z, false).unwrap());
    let bottom = level(2., 0.);
    let top = level(3., 2.);
    capture(&k, "revolution-unbounded", &revolution, &[vec![edge(&bottom, 0., 360., true)], vec![edge(&top, 0., 360., false)]],
        Some(Point3::new(0., 2., 0.)));

    let cylinder = cylinder(&identity, 2.);
    let chord = line(Point3::new(-2., 0., 0.), Point3::new(2., 0., 0.));
    let unsupported = seam_into_widest_gap(&k, &cylinder, &[], &[], None, 1e-7);
    let off = seam_into_widest_gap(&k, &cylinder, &[vec![edge(&bottom, 0., 180., true), edge(&chord, 0., 1., true)]], &[], None, 1e-7);
    let rejected = |r| f64::from(matches!(r, Err(solidcore::SolidError::InvalidInput { .. })));
    super::row("surface-place-seam-refusals", [rejected(unsupported), rejected(off)]);

    narrow_extrema(&k, &cylinder, &torus);
}

fn narrow_extrema(k: &Kernel, cylinder: &Surface, torus: &Surface) {
    let base = 2. * 0.25_f64.atan();
    let (sine, cosine) = base.sin_cos();

    let right = narrow_spline("cylinder-narrow", false);
    let bottom = circle(k, Point3::ZERO, Vec3::X, Vec3::Y, 2.);
    let top = circle(k, Vec3::Z, Vec3::X, Vec3::Y, 2.);
    let left = line(Point3::new(2., 0., 1.), Point3::new(2., 0., 0.));
    capture(k, "cylinder-narrow", cylinder, &[vec![edge(&bottom, 0., base.to_degrees(), true), edge(&right, 0., 1., true),
        edge(&top, 0., base.to_degrees(), false), edge(&left, 0., 1., true)]], None);

    let profile = narrow_spline("torus-narrow", true);
    let far_radial = Vec3::new(cosine, sine, 0.);
    let far = circle(k, 3. * far_radial, far_radial, Vec3::Z, 1.);
    let near = circle(k, Point3::new(3., 0., 0.), Vec3::X, Vec3::Z, 1.);
    let outer = circle(k, Point3::ZERO, Vec3::X, Vec3::Y, 4.);
    capture(k, "torus-narrow", torus, &[vec![edge(&outer, 0., base.to_degrees(), true), edge(&far, 0., base.to_degrees(), true),
        edge(&profile, 0., 1., false), edge(&near, 0., base.to_degrees(), false)]], None);
    capture(k, "torus-narrow-split", torus, &[vec![edge(&outer, 0., base.to_degrees(), true), edge(&far, 0., base.to_degrees(), true),
        edge(&profile, 0.50051, 1., false), edge(&profile, 0.50031, 0.50051, false), edge(&profile, 0., 0.50031, false),
        edge(&near, 0., base.to_degrees(), false)]], None);
}

fn narrow_spline(key: &str, toroidal: bool) -> Curve {
    const DEGREE: usize = 6;
    const KNOTS: [f64; 4] = [0., 0.50031, 0.50051, 1.];
    const MULTIPLICITIES: [usize; 4] = [7, 6, 6, 7];
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for i in 0..3 {
        let (a, b) = (KNOTS[i], KNOTS[i + 1]);
        // Rational circle coordinates from a half-angle tangent. The short middle span rises to 0.65.
        let q = [0.25, if i == 1 { 1.05 } else { 0.25 }, 0.25];
        let (cos_v, sin_v, w_v) = circle_polynomials(&q);
        let (x, y, z, w) = if toroidal {
            let (cos_u, sin_u, w_u) = circle_polynomials(&[a / 4., b / 4.]);
            let radial: Vec<_> = cos_v.iter().zip(&w_v).map(|(c, w)| c + 3. * w).collect();
            (product(&radial, &cos_u), product(&radial, &sin_u), product(&sin_v, &w_u), product(&w_v, &w_u))
        } else {
            (elevate(cos_v.iter().map(|c| 2. * c).collect(), DEGREE), elevate(sin_v.iter().map(|s| 2. * s).collect(), DEGREE),
                elevate(product(&[a, b], &w_v), DEGREE), elevate(w_v, DEGREE))
        };
        for j in usize::from(i != 0)..w.len() {
            points.push(Point3::new(x[j] / w[j], y[j] / w[j], z[j] / w[j]));
            weights.push(w[j]);
        }
    }
    let knots = KNOTS.into_iter().zip(MULTIPLICITIES).flat_map(|(k, m)| std::iter::repeat_n(k, m));
    let mut fixture = vec![DEGREE as f64, points.len() as f64];
    for (p, &weight) in points.iter().zip(&weights) {
        fixture.extend([p.x, p.y, p.z, weight]);
    }
    fixture.extend(knots);
    super::row(&format!("surface-seam-model-{key}"), fixture);
    Curve::from(BSplineCurve::create_canonical(&CanonicalData { dim: 3, degree: DEGREE, control_points: &points,
        form: BSplineCurveForm::Unspecified, knot_multiplicities: &MULTIPLICITIES, knots: &KNOTS, knot_type: KnotType::Unspecified,
        weights: Some(&weights), trim: None }).unwrap())
}

fn circle_polynomials(q: &[f64]) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let square = product(q, q);
    let cos = square.iter().map(|a| 1. - a).collect();
    let sin = elevate(q.iter().map(|a| 2. * a).collect(), square.len() - 1);
    let weights = square.iter().map(|a| 1. + a).collect();
    (cos, sin, weights)
}

fn elevate(mut data: Vec<f64>, degree: usize) -> Vec<f64> {
    while data.len() <= degree {
        let last = *data.last().unwrap();
        let n = data.len();
        let mut changed = vec![data[0]];
        changed.extend((1..n).map(|i| {
            let weight = i as f64 / n as f64;
            weight * data[i - 1] + (1. - weight) * data[i]
        }));
        changed.push(last);
        data = changed;
    }
    data
}

fn product(a: &[f64], b: &[f64]) -> Vec<f64> {
    fn choose(n: usize, k: usize) -> f64 {
        (0..k).fold(1., |product, i| product * (n - i) as f64 / (i + 1) as f64)
    }
    let (m, n) = (a.len() - 1, b.len() - 1);
    let mut coefficients = vec![0.; m + n + 1];
    for (i, &x) in a.iter().enumerate() {
        for (j, &y) in b.iter().enumerate() {
            coefficients[i + j] += x * y * choose(m, i) * choose(n, j) / choose(m + n, i + j);
        }
    }
    coefficients
}
