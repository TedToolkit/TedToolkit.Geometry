// Replays the pinned SolidCore WR-685 cases and spherical zone primitive.
use solidcore::{
    Kernel,
    blend::{
        fillet_executive::session::FilletSession, fillet_standard_solver::p1::FilletLaw,
        law_corners::sphere_zone,
    },
    geom::extent1d::Extent1d,
    kernel::UpstreamFixes,
    math::Point3,
    nurbs::b_spline_curve::p1::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
    primitive::api_primitives::create_box,
    topology::{brep::validation::{CheckLevel, check_brep}, edge},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let zone = sphere_zone(
        Point3::new(10., 18., 18.), 2., Point3::new(10., 18., 20.), Point3::new(10., 20., 18.),
        Point3::new(9.8362146258571865, 19.409463435357033, 19.409463435357033),
        Point3::new(10.163785374142813, 19.409463435357033, 19.409463435357033),
    )?;
    let net = zone.net().control_point_net()?;
    print!("sphere-zone");
    for (point, weight) in net.points.iter().zip(net.weights.iter()) {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{weight:.17e}", point.x, point.y, point.z);
    }
    println!();

    let cube = [20.; 3];
    let a = Point3::new(0., 20., 20.);
    let b = Point3::new(20., 20., 20.);
    round("dip", cube, a, b, 1, &[0., 0., 0.5, 1., 1.], &[4., 2., 4.])?;
    round("quadratic-dip", cube, b, a, 2, &[0., 0., 0., 0.5, 0.5, 1., 1., 1.], &[4., 3., 2., 3., 4.])?;
    round("mixed", cube, a, b, 1, &[0., 0., 0.25, 0.75, 1., 1.], &[4., 2., 4., 2.])?;
    let a = Point3::new(10., 0., 30.);
    let b = Point3::new(10., 20., 30.);
    round("peak", [10., 20., 30.], a, b, 1, &[0., 0., 0.5, 1., 1.], &[2., 3., 2.])?;
    let quadratic = &[0., 0., 0., 0.5, 0.5, 1., 1., 1.];
    round("nonaffine-dip", cube, Point3::new(0., 20., 20.), Point3::new(20., 20., 20.),
        2, quadratic, &[4., 3.25, 2., 2.75, 4.])?;
    round("nonaffine-peak", [10., 20., 30.], a, b, 2, quadratic, &[2., 2.35, 3., 2.76, 2.])?;
    let weights = Some(&[1., 0.99, 1., 1.01, 1.][..]);
    round_with_weights("rational-dip", cube, Point3::new(0., 20., 20.), Point3::new(20., 20., 20.),
        2, quadratic, &[4., 3.25, 2., 2.75, 4.], weights)?;
    round_with_weights("rational-peak", [10., 20., 30.], a, b, 2, quadratic, &[2., 2.35, 3., 2.76, 2.], weights)
}

fn round(
    name: &str, size: [f64; 3], start: Point3, end: Point3,
    degree: usize, expanded: &[f64], radii: &[f64],
) -> Result<(), Box<dyn Error>> {
    round_with_weights(name, size, start, end, degree, expanded, radii, None)
}

fn round_with_weights(
    name: &str, [length, width, height]: [f64; 3], start: Point3, end: Point3,
    degree: usize, expanded: &[f64], radii: &[f64], weights: Option<&[f64]>,
) -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    kernel.fixes.clone_from(&UpstreamFixes::all());
    let mut body = create_box(&mut kernel, Point3::ZERO, length, width, height)?;
    let selected = super::ball_corners::pick(&kernel, &body, (start + end) * 0.5)?;
    let range = edge::interval(&body, selected)?;
    let curve = edge::curve(&body, selected)?.ok_or("Missing box edge curve")?;
    let reverse = curve.evaluate_point(&kernel, range.min())?.distance(end) < 1e-9;
    let full: Vec<_> = (0..expanded.len())
        .map(|i| if reverse { 1. - expanded[expanded.len() - i - 1] } else { expanded[i] })
        .collect();
    let mut knots = Vec::new();
    let mut copies = Vec::new();
    for &knot in &full {
        if knots.last() == Some(&knot) {
            *copies.last_mut().ok_or("Missing knot multiplicity")? += 1;
        } else {
            knots.push(knot);
            copies.push(1);
        }
    }
    let controls: Vec<_> = (0..radii.len()).map(|i| {
        let r = radii[if reverse { radii.len() - 1 - i } else { i }];
        let station = full[i + 1..=i + degree].iter().sum::<f64>() / degree as f64;
        Point3::new(r, station, 0.)
    }).collect();
    let weights = weights.map(|values| {
        let mut result = values.to_vec();
        if reverse {
            result.reverse();
        }
        result
    });
    let law = BSplineCurve::create_canonical(&CanonicalData {
        dim: 3, degree, control_points: &controls, form: BSplineCurveForm::default(),
        knot_multiplicities: &copies, knots: &knots, knot_type: KnotType::default(), weights: weights.as_deref(), trim: None,
    })?;
    let extent = Extent1d::from_min_max(0., 1.);
    let law = FilletLaw::bspline(law, &extent);
    print!("{name}-corners");
    for fraction in law.corner_parameters(&extent, reverse)? {
        print!("\t{fraction:.17e}");
    }
    println!();
    {
        let mut session = FilletSession::new(&mut kernel, &mut body)?;
        let base_radius = radii[0].max(radii[radii.len() - 1]);
        session.prepare_variable_radius_edges(&mut kernel, &[selected], base_radius, law, 1, 1)?;
        session.do_fillet(&mut kernel)?;
    }
    if !check_brep(&mut kernel, &mut body, CheckLevel::Level2)?.lines().is_empty() {
        return Err(format!("Invalid WR-685 solid {name}").into());
    }
    super::rounded_boxes::write_observations(name, &mut kernel, &mut body, length.hypot(width).hypot(height))
}
