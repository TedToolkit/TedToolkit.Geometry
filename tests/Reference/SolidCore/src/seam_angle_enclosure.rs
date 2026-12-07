use solidcore::{
    Kernel,
    geom::extent1d::Extent1d,
    math::Point3,
    nurbs::{
        b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface,
        crv_basic::Curve as NurbCurve, math::{CPoint, NOW}, srf_basic::Surface as NurbSurface,
    },
    primitive::api_primitives::create_box,
    query::{
        api_queries::get_edges,
        seam_bound::{edge_seam_angle_enclosure, seam_angle_enclosure, seam_angle_lower_bound, seam_angle_within},
    },
    surface::surface::Surface,
};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut k = Kernel::default();
    let curve = BSplineCurve::create_line_segment(3, Point3::ZERO, Point3::new(1., 0., 0.))?;
    let flat = leaning(0., 0.);
    let tilt = leaning(1e-3, 0.);
    let varying = leaning(1e-3, 2e-3);
    let turn = leaning(0., 0.5);
    let turn_and_tilt = leaning(1e-3, 0.5);
    let triangle = triangle(2e-3);
    let full = Extent1d::from_min_max(0., 1.);
    let half = Extent1d::from_min_max(0., 0.5);
    for (name, sides, interval, limit, budget) in [
        ("planes", [&flat, &tilt], full, 1e-3_f64.atan() + 1e-12, 256),
        ("quadratic", [&flat, &varying], full, 3e-3_f64.atan() + 1e-7, 4096),
        ("half-reversed-sides", [&varying, &flat], half, 1.5e-3_f64.atan() + 1e-7, 4096),
        ("turn-together", [&turn, &turn_and_tilt], full, 1e-3_f64.atan() * 1.2, 256),
        ("above-limit", [&turn, &turn_and_tilt], full, 1e-3_f64.atan() * (1. - 1e-6), 4096),
        ("exhausted-budget", [&flat, &tilt], full, 1e-3_f64.atan() + 1e-12, 0),
        ("triangle-apex", [&triangle, &flat], full, 2e-3_f64.atan() + 1e-4, 4096),
    ] {
        observe(&k, name, &curve, interval, sides, limit, budget)?;
    }
    let fan = curved_fan();
    observe(&k, "curved-apex", &curve, full, [&flat, &fan], 0.004, 4096)?;
    for (name, y, z) in [("offset-interior", 0.1, 0.0005), ("offset-domain-edge", 1.001, 0.0003)] {
        let displaced = BSplineCurve::create_line_segment(3, Point3::new(0., y, z), Point3::new(1., y, z))?;
        observe(&k, name, &displaced, full, [&flat, &varying], 0.01, 4096)?;
    }
    let (arc, cylinder, cone) = semicircle_seam()?;
    observe(&k, "rational-span-seam", &arc, full, [&cylinder, &cone], 0.02, 4096)?;
    let clipped = Extent1d::from_min_max(0.25, 0.75);
    observe(&k, "rational-clipped-seam", &arc, clipped, [&cone, &cylinder], 0.02, 4096)?;
    let folded = folded_support()?;
    let tilted_plane = leaning(0.02, 0.);
    for (name, z) in [("competing-lower", -0.002), ("competing-upper", 0.002),
        ("near-lower-sheet", -0.024), ("near-upper-sheet", 0.024)] {
        let displaced = BSplineCurve::create_line_segment(3, Point3::new(0., 0.7, z), Point3::new(1., 0.7, z))?;
        observe(&k, name, &displaced, full, [&tilted_plane, &folded], 0.025, 4096)?;
    }
    let body = create_box(&mut k, Point3::ZERO, 1., 2., 3.)?;
    let edge = get_edges(&body)?[0];
    let angle = std::f64::consts::FRAC_PI_2;
    let right = edge_seam_angle_enclosure(&k, &body, edge, angle)?.ok_or("box angle not enclosed")?;
    row("box-edge", &[right.lower, right.upper]);
    row("zero-interval", &[f64::from(seam_angle_enclosure(
        &k, &curve, Extent1d::from_raw(0.5, 0.5), [&flat, &tilt], angle).is_err())]);
    Ok(())
}

fn observe(k: &Kernel, name: &str, curve: &BSplineCurve, interval: Extent1d, sides: [&Surface; 2],
    limit: f64, budget: usize) -> Result<(), Box<dyn std::error::Error>> {
    let enclosure = seam_angle_enclosure(k, curve, interval, sides, limit)?;
    let station = seam_angle_lower_bound(k, curve, interval, sides)?;
    let within = seam_angle_within(k, curve, interval, sides, limit, budget)?;
    let (lower, upper) = enclosure.map_or((0., 0.), |value| (value.lower, value.upper));
    row(name, &[limit, budget as f64, f64::from(enclosure.is_some()), lower, upper,
        f64::from(station.is_some()), station.unwrap_or(0.), f64::from(within)]);
    Ok(())
}

fn leaning(a: f64, b: f64) -> Surface {
    let coefficients = [a, a, a + b];
    let points = (0..3).map(|i| [-1., 1.].into_iter().map(|y| {
        CPoint::new(0.5 * i as f64, y, y * coefficients[i], NOW)
    }).collect()).collect();
    let net = NurbSurface::new(points, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]).unwrap();
    Surface::from(BSplineSurface::from_nurb(net, false))
}

fn triangle(a: f64) -> Surface {
    let apex = CPoint::new(1., 0., 0., NOW);
    let points = vec![vec![CPoint::new(0., 0., 0., NOW), apex],
        vec![CPoint::new(0., 1., a, NOW), apex]];
    let net = NurbSurface::new(points, 1, 1, vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]).unwrap();
    Surface::from(BSplineSurface::from_nurb(net, false))
}

fn curved_fan() -> Surface {
    let apex = CPoint::new(1., 0., 0., NOW);
    let points = vec![vec![CPoint::new(0., 0., 0., NOW), apex],
        vec![CPoint::new(0., 0.5, 0.001, NOW), apex], vec![CPoint::new(0., 1., 0., NOW), apex]];
    let net = NurbSurface::new(points, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]).unwrap();
    Surface::from(BSplineSurface::from_nurb(net, false))
}

fn semicircle_seam() -> Result<(BSplineCurve, Surface, Surface), Box<dyn std::error::Error>> {
    let w = 0.5_f64.sqrt();
    let points = [(1., 0., 1.), (1., 1., w), (0., 1., 1.), (-1., 1., w), (-1., 0., 1.)];
    let knots = vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.];
    let arc = points.iter().map(|&(x, y, w)| CPoint::new(x * w, y * w, 0., w)).collect();
    let arc = BSplineCurve::from_nurb(NurbCurve::new(arc, 2, knots.clone())?, 3, false);
    let support = |top_radius| -> Result<Surface, Box<dyn std::error::Error>> {
        let controls = points.iter().map(|&(x, y, w)| vec![
            CPoint::new(x * w, y * w, 0., w),
            CPoint::new(x * top_radius * w, y * top_radius * w, w, w),
        ]).collect();
        let net = NurbSurface::new(controls, 2, 1, knots.clone(), vec![0., 0., 1., 1.])?;
        Ok(Surface::from(BSplineSurface::from_nurb(net, false)))
    };
    Ok((arc, support(1.)?, support(1.01)?))
}

fn folded_support() -> Result<Surface, Box<dyn std::error::Error>> {
    let controls = [0., 1.].into_iter().map(|x| vec![
        CPoint::new(x, 1., -0.03, NOW),
        CPoint::new(x, -1., 0., NOW),
        CPoint::new(x, 1., 0.03, NOW),
    ]).collect();
    let net = NurbSurface::new(controls, 1, 2, vec![0., 0., 1., 1.], vec![0., 0., 0., 1., 1., 1.])?;
    Ok(Surface::from(BSplineSurface::from_nurb(net, false)))
}

fn row(name: &str, values: &[f64]) {
    print!("{name}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
