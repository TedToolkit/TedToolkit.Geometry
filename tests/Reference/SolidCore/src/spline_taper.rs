// Replays taper_closing_to_a_point_rounds_the_wedge at the pinned revision.
use solidcore::{
    Brep, Kernel,
    blend::{fillet_executive::session::FilletSession, fillet_standard_solver::p1::{FilletLaw, FilletLawKind}},
    boolean::api_brep::boolean_union,
    curve::curve::Curve,
    math::{Point3, Vec3},
    nurbs::b_spline_curve::p1::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
    primitive::api_curves::create_line_segment,
    sweep::api_brep::create_linear_sweep,
    topology::{edge, brep::p5::{StitchAndOrientOptions, stitch_and_orient}},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(64 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "Spline taper reference panicked")?.map_err(Into::into)
}

fn capture() -> Result<(), Box<dyn Error>> {
    for (name, fixes, weighted) in [("wedge-default", false, false), ("wedge-all", true, false), ("wedge-rational", false, true)] {
        let mut kernel = Kernel::default();
        if fixes {
            kernel.fixes = solidcore::kernel::UpstreamFixes::all();
        }
        let wedge = prism(&mut kernel, &[(0., 0.), (40., 0.), (0., 20.)], 0., 15.)?;
        let wall = prism(&mut kernel, &[(40., 0.), (0., 20.), (0., 30.), (40., 30.)], -15., 45.)?;
        let mut body = boolean_union(&mut kernel, wedge, wall)?;
        if name == "wedge-default" && let Some(path) = std::env::var_os("TEDTOOLKIT_SPLINE_TAPER_SOURCE_PATH") {
            use solidcore_step::write::product::{ExportBody, Header, bodies};
            let (record, _) = solidcore_convert::brep::to_record(&mut kernel, &mut body)?;
            let header = Header { file_name: "wedge-source.stp".into(), ..Header::default() };
            let body = ExportBody { name: "Wedge".into(), record: &record, color: None, faces: vec![] };
            std::fs::write(path, bodies(vec![body], &header)?)?;
        }
        super::variable_edge_junctions::write_measured_round(&format!("{name}-source"), &mut kernel, &mut body, 67.)?;
        let selected = super::ball_corners::pick(&kernel, &body, Point3::new(20., 0., 15.))?;
        let interval = edge::interval(&body, selected)?;
        let curve = edge::curve(&body, selected)?.ok_or("Missing wedge taper curve")?;
        let reverse = curve.evaluate_point(&kernel, interval.min())?.x > curve.evaluate_point(&kernel, interval.max())?.x;
        let law = taper(reverse, weighted)?;
        {
            let mut session = FilletSession::new(&mut kernel, &mut body)?;
            session.prepare_variable_radius_edges(&mut kernel, &[selected], 13.5, law, 1, 1)?;
            session.create_corners(&mut kernel, None)?;
            session.do_filleting(&mut kernel, None)?;
        }
        stitch_and_orient(&mut kernel, &mut body, &StitchAndOrientOptions::default())?;
        super::variable_edge_junctions::write_measured_round(name, &mut kernel, &mut body, 67.)?;
    }
    double_tips()
}

fn double_tips() -> Result<(), Box<dyn Error>> {
    use solidcore::primitive::api_primitives::create_box;
    for (name, degree, radii, knots, mults, mut weights) in [
        ("double-tip-cubic", 3, vec![0., 4., 3., 0.], vec![0., 1.], vec![4, 4], None),
        ("double-tip-rational", 3, vec![0., 4., 3., 0.], vec![0., 1.], vec![4, 4], Some(vec![1., 0.94, 1.06, 1.])),
        ("double-tip-peak", 1, vec![0., 4., 0.], vec![0., 0.5, 1.], vec![2, 1, 2], None),
        ("double-tip-quadratic-peak", 2, vec![0., 2.6, 4., 2.6, 0.], vec![0., 0.5, 1.], vec![3, 2, 3], None),
    ] {
        let mut k = Kernel::default();
        let mut body = create_box(&mut k, Point3::ZERO, 10., 20., 30.)?;
        let id = super::ball_corners::pick(&k, &body, Point3::new(10., 10., 30.))?;
        let interval = edge::interval(&body, id)?;
        let spatial = edge::curve(&body, id)?.ok_or("Missing source edge")?;
        let reverse = spatial.evaluate_point(&k, interval.min())?.y > spatial.evaluate_point(&k, interval.max())?.y;
        if reverse && let Some(weights) = &mut weights {
            weights.reverse();
        }
        let expanded: Vec<_> = knots.iter().zip(mults.iter()).flat_map(|(&t, &n)| std::iter::repeat_n(t, n)).collect();
        let controls: Vec<_> = (0..radii.len()).map(|i| {
            let j = if reverse { radii.len() - 1 - i } else { i };
            let t = expanded[i+1..=i+degree].iter().sum::<f64>() / degree as f64;
            Point3::new(radii[j], t, 0.)
        }).collect();
        let law = BSplineCurve::create_canonical(&CanonicalData {
            dim: 3, degree, control_points: &controls, form: BSplineCurveForm::Unspecified,
            knot_multiplicities: &mults, knots: &knots, knot_type: KnotType::Unspecified,
            weights: weights.as_deref(), trim: None,
        })?;
        let law = FilletLaw::new(FilletLawKind::BSpline { law_curve: law, extended_law: None });
        {
            let mut session = FilletSession::new(&mut k, &mut body)?;
            session.prepare_variable_radius_edges(&mut k, &[id], 4., law, 1, 1)?;
            session.create_corners(&mut k, None)?;
            session.do_filleting(&mut k, None)?;
        }
        stitch_and_orient(&mut k, &mut body, &StitchAndOrientOptions::default())?;
        super::variable_edge_junctions::write_measured_round(name, &mut k, &mut body, 1400.0_f64.sqrt())?;
    }
    Ok(())
}

fn prism(kernel: &mut Kernel, points: &[(f64, f64)], z: f64, height: f64) -> Result<Brep, Box<dyn Error>> {
    let curves = points.iter().zip(points.iter().cycle().skip(1)).map(|(&(x0, y0), &(x1, y1))|
        create_line_segment(Point3::new(x0, y0, z), Point3::new(x1, y1, z)).map(Curve::from))
        .collect::<Result<Vec<_>, _>>()?;
    let chain: Vec<_> = curves.iter().map(Some).collect();
    Ok(create_linear_sweep(kernel, &chain, Vec3::new(0., 0., 1.), height, true)?)
}

fn taper(reverse: bool, weighted: bool) -> Result<FilletLaw, Box<dyn Error>> {
    let knots = [0., 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.];
    let multiplicities = [4, 1, 1, 1, 1, 1, 1, 1, 4];
    let expanded: Vec<_> = knots.iter().zip(multiplicities).flat_map(|(&k, count)| std::iter::repeat_n(k, count)).collect();
    let controls: Vec<_> = (0..11).map(|i| {
        let fraction = expanded[i+1..=i+3].iter().sum::<f64>() / 3.;
        let station = if reverse { 1. - fraction } else { fraction };
        Point3::new(0.9 * 15.0_f64.min(20. * (1. - station)), fraction, 0.)
    }).collect();
    let weights = [1., 1., 0.99, 1.01, 0.97, 1.03, 0.97, 1.01, 0.99, 1., 1.];
    let law_curve = BSplineCurve::create_canonical(&CanonicalData {
        dim: 3, degree: 3, control_points: &controls, form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &multiplicities, knots: &knots, knot_type: KnotType::Unspecified,
        weights: weighted.then_some(&weights), trim: None,
    })?;
    Ok(FilletLaw::new(FilletLawKind::BSpline { law_curve, extended_law: None }))
}
