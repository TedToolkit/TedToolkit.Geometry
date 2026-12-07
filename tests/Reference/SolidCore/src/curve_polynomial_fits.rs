use std::error::Error;

use solidcore::nurbs::crv_approx::{CircArcData, approx_circ_arc_with_crv_data, approx_nurbs_with_non_rat_crv,
    arc_cpts_function, calc_num_cpts_to_approx_arc};
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::crv_fit::{p1::ParamMethod, p3::ParamSource};
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::CPoint;
use solidcore::Vec3;

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let table = arc_cpts_function(3)?;
    let mut indices = Vec::new();
    for (degree, sweep, tolerance) in [(3, 90., 0.001), (2, 360., 0.1), (4, 45., 1.), (2, 180., 1e-9),
        (2, 180., 1e-5), (3, 100., 0.003), (4, 246., 0.5), (4, 246., 2.), (3, 100., 0.003)] {
        let custom = (indices.len() == 8).then_some(&table);
        indices.push(calc_num_cpts_to_approx_arc(tolerance, sweep, degree, custom)? as f64);
    }
    print_row("polynomial-fit-table", indices);

    let arc = circle_arc(10., 120.);
    for (key, degree, count) in [("quadratic-3", 2, 3), ("quadratic-4", 2, 4), ("cubic-4", 3, 4),
        ("cubic-5", 3, 5), ("quartic-5", 4, 5), ("quartic-6", 4, 6)] {
        emit_net(key, &approx_circ_arc_with_crv_data(&arc, degree, count - 1)?);
    }
    emit_net("wrapped", &approx_circ_arc_with_crv_data(&circle_arc(300., 60.), 4, 8)?);
    emit_net("full", &approx_circ_arc_with_crv_data(&circle_arc(0., 0.), 3, 14)?);
    let mut endpoints = arc;
    endpoints.start += Vec3::new(0.02, -0.01, 0.05);
    endpoints.end += Vec3::new(-0.01, 0.02, 0.05);
    emit_net("endpoints", &approx_circ_arc_with_crv_data(&endpoints, 3, 7)?);

    let quarter = quarter_curve()?;
    let spatial = spatial_curve()?;
    for (key, source, tolerance, degree, spacing, tangent) in [
        ("inherited", &quarter, 1e-4, 3, ParamSource::Inherited, false),
        ("chord", &quarter, 1e-4, 3, ParamSource::Method(ParamMethod::ChordLength), true),
        ("tangent", &quarter, 1e-4, 2, ParamSource::Inherited, true),
        ("linear", &quarter, 1e-3, 1, ParamSource::Inherited, false),
        ("uniform", &spatial, 2e-4, 3, ParamSource::Method(ParamMethod::Uniform), false),
        ("centripetal", &spatial, 2e-4, 4, ParamSource::Method(ParamMethod::Centripetal), true),
    ] {
        let fitted = approx_nurbs_with_non_rat_crv(source, tolerance, degree, spacing, tangent)?;
        emit_samples(key, &fitted)?;
    }

    let signed = projective_curve(-0.25, false)?;
    let zero = projective_curve(0., false)?;
    let raw = approx_nurbs_with_non_rat_crv(&zero, 2e-4, 2, ParamSource::Inherited, true);
    let finite = raw.as_ref().is_ok_and(|fit| fit.eval(0.5, Side::Left).is_ok_and(|p|
        p.x.is_finite() && p.y.is_finite() && p.z.is_finite()));
    print_row("polynomial-fit-zero-weight-native-status", [
        f64::from(u8::from(raw.is_ok())), f64::from(u8::from(finite)),
    ]);
    // One midpoint knot insertion preserves the curve and makes all its control weights positive.
    let inserted = Curve::new(vec![CPoint::new(0., 0., 0., 1.), CPoint::new(0.4, 0.2, 0.15, 0.5),
        CPoint::new(1.1, 0.5, -0.2, 0.5), CPoint::new(1.4, 0.6, -0.7, 1.)],
        2, vec![-2., -2., -2., 0.5, 3., 3., 3.])?;
    let planar = projective_curve(-0.25, true)?;
    for (key, source, degree, spacing, tangent) in [
        ("signed", &signed, 3, ParamSource::Inherited, false),
        ("zero-weight", &inserted, 2, ParamSource::Inherited, true),
        ("planar-signed", &planar, 3, ParamSource::Method(ParamMethod::ChordLength), true),
    ] {
        let fitted = approx_nurbs_with_non_rat_crv(source, 2e-4, degree, spacing, tangent)?;
        emit_samples(key, &fitted)?;
        if !source.is_3d() {
            print_row("polynomial-fit-planar-dimension", [f64::from(u8::from(fitted.is_3d()))]);
        }
    }

    print_row("polynomial-fit-refusals", [
        arc_cpts_function(1).is_err(),
        calc_num_cpts_to_approx_arc(0.1, 0., 3, None).is_err(),
        approx_circ_arc_with_crv_data(&circle_arc(0., 180.), 2, 2).is_err(),
        approx_circ_arc_with_crv_data(&arc, 3, 2).is_err(),
        approx_circ_arc_with_crv_data(&arc, 4, i64::MAX as usize).is_err(),
        approx_nurbs_with_non_rat_crv(&quarter, 0., 3, ParamSource::Inherited, false).is_err(),
        approx_nurbs_with_non_rat_crv(&quarter, 1e-20, 3, ParamSource::Inherited, false).is_err(),
        approx_nurbs_with_non_rat_crv(&quarter, 1e-3, 1, ParamSource::Inherited, true).is_err(),
    ].map(|flag| f64::from(u8::from(flag))));
    Ok(())
}

fn circle_arc(start_angle: f64, end_angle: f64) -> CircArcData {
    let center = Vec3::new(1., 2., 3.);
    let radius = 2.;
    let x = Vec3::Y;
    let y = Vec3::Z;
    let point = |angle: f64| center + radius * (angle.to_radians().cos() * x + angle.to_radians().sin() * y);
    CircArcData { center, x, y, radius, start_angle, end_angle, start: point(start_angle), end: point(end_angle) }
}

fn quarter_curve() -> Result<Curve, solidcore::SolidError> {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    Curve::new(vec![CPoint::new(1., 0., 0., 1.), CPoint::new(w, w, 0., w), CPoint::new(0., 1., 0., 1.)],
        2, vec![-2., -2., -2., 3., 3., 3.])
}

fn spatial_curve() -> Result<Curve, solidcore::SolidError> {
    let points = [(0., 0., 0., 1.), (1., 2., -1., 0.7), (2., 3., 2., 1.3),
        (3., -1., 3., 2.), (5., 0., 1., 1.)];
    Curve::new(points.into_iter().map(|(x, y, z, w)| CPoint::weighted(Vec3::new(x, y, z), w)).collect(),
        2, vec![-2., -2., -2., -0.7, 1.1, 3., 3., 3.])
}

fn projective_curve(middle_weight: f64, planar: bool) -> Result<Curve, solidcore::SolidError> {
    let points = vec![CPoint::new(0., 0., 0., 1.), CPoint::new(0.8, 0.4, if planar { 0. } else { 0.3 }, middle_weight),
        CPoint::new(1.4, 0.6, if planar { 0. } else { -0.7 }, 1.)];
    let mut curve = Curve::new(points, 2, vec![-2., -2., -2., 3., 3., 3.])?;
    if planar {
        curve.to_2d();
    }
    Ok(curve)
}

fn emit_net(key: &str, curve: &Curve) {
    let mut values = curve.knots().to_vec();
    for control in curve.cpts() {
        let p = control.to_euclid();
        values.extend([p.x, p.y, p.z]);
    }
    print_row(&format!("polynomial-fit-{key}"), values);
}

fn emit_samples(key: &str, curve: &Curve) -> Result<(), Box<dyn Error>> {
    let (lower, upper) = curve.param_bounds();
    let mut values = vec![lower, upper, f64::from(u8::from(curve.is_rational()))];
    for f in [0., 0.13, 0.25, 0.43, 0.5, 0.7, 0.91, 1.] {
        let p = curve.eval(lower + f * (upper - lower), Side::Left)?;
        values.extend([p.x, p.y, p.z]);
    }
    for t in [lower, upper] {
        let d = curve.derivs(t, Side::Left, 1)?[1];
        values.extend([d.x, d.y, d.z]);
    }
    print_row(&format!("polynomial-fit-{key}"), values);
    Ok(())
}
