// Adapts the straight-edge setup in solidcore/tests/wr646_variable_round_follows_law.rs.
use solidcore::{
    Kernel,
    blend::{fillet_executive::session::FilletSession, fillet_standard_solver::p1::FilletLaw},
    geom::extent1d::Extent1d,
    math::Point3,
    nurbs::b_spline_curve::p1::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
    primitive::api_primitives::create_box,
    topology::brep::{p5::{StitchAndOrientOptions, stitch_and_orient}, validation::{CheckLevel, check_brep}},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    for (name, length, width, height, [start, end]) in [
        ("increasing", 12.0_f64, 8.0_f64, 10.0_f64, [1.1, 2.7]),
        ("decreasing", 14., 7., 9., [3., 1.2]),
    ] {
        round_box(name, length, width, height, &[start, end])?;
    }
    Ok(())
}

pub(super) fn round_box(name: &str, length: f64, width: f64, height: f64, radii: &[f64]) -> Result<(), Box<dyn Error>> {
    round_box_with_knots(name, [length, width, height], radii, radii.len() - 1, &[0., 1.], &[radii.len(), radii.len()])
}

pub(super) fn round_box_with_knots(
    name: &str, size: [f64; 3], radii: &[f64], degree: usize, knots: &[f64], multiplicities: &[usize],
) -> Result<(), Box<dyn Error>> {
    round_box_with_law(name, size, radii, degree, knots, multiplicities, None)
}

pub(super) fn round_box_with_law(
    name: &str, [length, width, height]: [f64; 3], radii: &[f64], degree: usize, knots: &[f64], multiplicities: &[usize],
    weights: Option<&[f64]>,
) -> Result<(), Box<dyn Error>> {
        let mut k = Kernel::default();
        k.fixes.fillet_variable_span_follows_fillet = true;
        let mut body = create_box(&mut k, Point3::ZERO, length, width, height)?;
        let edge = super::ball_corners::pick(&k, &body, Point3::new(length / 2., 0., 0.))?;
        let controls: Vec<_> = radii.iter().map(|&r| Point3::new(r, 0., 0.)).collect();
        let law = BSplineCurve::create_canonical(&CanonicalData {
            dim: 3,
            degree,
            control_points: &controls,
            form: BSplineCurveForm::default(),
            knot_multiplicities: multiplicities,
            knots,
            knot_type: KnotType::default(),
            weights,
            trim: None,
        })?;
        {
            let mut session = FilletSession::new(&mut k, &mut body)?;
            let max_radius = radii.iter().copied().fold(0.0_f64, f64::max);
            session.prepare_variable_radius_edges(&mut k, &[edge], max_radius, FilletLaw::bspline(law, &Extent1d::from_min_max(0., 1.)), 1, 1)?;
            session.do_fillet(&mut k)?;
        }
        stitch_and_orient(&mut k, &mut body, &StitchAndOrientOptions::default())?;
        if !check_brep(&mut k, &mut body, CheckLevel::Level2)?.lines().is_empty() {
            return Err(format!("Invalid variable-radius solid {name}").into());
        }
        let (record, _) = solidcore_convert::brep::to_record(&mut k, &mut body)?;
        print!("{name}-vertices");
        for vertex in &record.vertices {
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", vertex.point[0], vertex.point[1], vertex.point[2]);
        }
        println!();
        super::rounded_boxes::write_observations(name, &mut k, &mut body, length.hypot(width).hypot(height))?;
    Ok(())
}
