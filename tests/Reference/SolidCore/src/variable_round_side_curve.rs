use std::error::Error;

use solidcore::{
    Kernel, Point3,
    blend::{
        fillet_executive::{p1::{FilletLaw, FilletLawKind}, session::FilletSession},
    },
    nurbs::b_spline_curve::p1::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
    primitive::api_primitives::create_box,
    topology::{edge, brep::{p5::{StitchAndOrientOptions, stitch_and_orient}, validation::{CheckLevel, check_brep}}},
};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    // issue_2704_gn_side_curve: the first touch section is oblique on the box's end plane.
    for (name, a, b) in [("4-0", 4., 0.), ("0-4", 0., 4.), ("4-2", 4., 2.), ("2-4", 2., 4.),
        ("2-0", 2., 0.), ("0-2", 0., 2.), ("8-4", 8., 4.), ("4-8", 4., 8.), ("4-half", 4., 0.5), ("half-4", 0.5, 4.)]
    {
        let mut k = Kernel::default();
        let mut solid = create_box(&mut k, Point3::ZERO, 10., 20., 30.)?;
        let id = super::ball_corners::pick(&k, &solid, Point3::new(10., 10., 30.))?;
        let curve = edge::curve(&solid, id)?.ok_or("sharp edge curve")?;
        let interval = edge::interval(&solid, id)?;
        let first = curve.evaluate_point(&k, interval.min())?;
        let (start, end) = if first.y < 10. { (a, b) } else { (b, a) };
        let law = BSplineCurve::create_canonical(&CanonicalData {
            dim: 3, degree: 1, control_points: &[Point3::new(start, 0., 0.), Point3::new(end, 1., 0.)],
            form: BSplineCurveForm::Unspecified, knot_multiplicities: &[2, 2], knots: &[0., 1.],
            knot_type: KnotType::Unspecified, weights: None, trim: None,
        })?;
        {
            let mut session = FilletSession::new(&mut k, &mut solid)?;
            session.prepare_variable_radius_edges(&mut k, &[id], a.max(b),
                FilletLaw::new(FilletLawKind::BSpline { law_curve: law, extended_law: None }), 1, 1)?;
            session.do_fillet(&mut k)?;
        }
        stitch_and_orient(&mut k, &mut solid, &StitchAndOrientOptions::default())?;
        if !check_brep(&mut k, &mut solid, CheckLevel::Level2)?.lines().is_empty() {
            return Err(format!("invalid side curve for {name}").into());
        }
        let volume = solidcore_ops::Body::from_kernel(solid.clone_standing_for_self()?).volume(1e-8)?;
        println!("{name}\t{a:.17e}\t{b:.17e}\t{:.17e}\t{}\t{}\t{}", 6000. - volume,
            solid.faces().ids().count(), solid.edges().ids().count(), solid.vertices().ids().count());
    }
    Ok(())
}
