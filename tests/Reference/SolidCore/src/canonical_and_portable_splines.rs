use std::error::Error;

use solidcore::{Kernel, Vec3};
use solidcore::curve::curve::Curve;
use solidcore::geom::{extent1d::Extent1d, extent2d::Extent2d};
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use solidcore::nurbs::crv_fit::p1::ParamMethod;
use solidcore::nurbs::math::NOZ;
use solidcore::primitive::api_curve_ops::{create_curve_interp_points, evaluate_continuity, make_curves_compatible};

use super::iges_splines::{emit_named_curve, emit_named_surface};
use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let sites = points();
    let expanded = [0., 1., 2., 3., 4., 5., 6., 7.];
    let trim = Extent1d::from_min_max(2.2, 4.6);
    let weights = [1., 0.75, 1.2, 1.5, 0.8];
    for (key, bounds) in [("canonical-trim", Some(trim)), ("canonical-default", None)] {
        emit_named_curve(key, curve(3, 2, &sites, &expanded, &[1; 8], Some(&weights), bounds)?.get_or_create_gw_nurb()?)?;
    }
    let planar = sites[..4].iter().map(|x| Vec3::new(x.x, x.y, NOZ)).collect::<Vec<_>>();
    emit_named_curve("canonical-planar", curve(2, 2, &planar, &[0., 0.5, 1.], &[3, 1, 3], Some(&weights[..4]),
        Some(Extent1d::from_min_max(0.2, 0.8)))?.get_or_create_gw_nurb()?)?;
    emit_named_curve("canonical-huge-tail", curve(3, 1, &sites[..2], &[0., 1.], &[2, i32::MAX as usize],
        None, None)?.get_or_create_gw_nurb()?)?;
    emit_named_curve("canonical-ignored-tail", curve(3, 1, &sites[..2], &[0., 1., 8.], &[2, 2, 1],
        None, Some(Extent1d::from_min_max(0.2, 0.8)))?.get_or_create_gw_nurb()?)?;

    let controls = surface_points();
    let surface_trim = Extent2d::from_bounds(0.15, -1.1, 0.8, 2.2);
    let rational = surface(&controls, &[2, 2], &[3, 3], Some(&[1., 0.8, 1.2, 1.3, 0.9, 1.5]), Some(surface_trim))?;
    emit_named_surface("canonical-surface-trim", rational.gw_nurb().ok_or("missing canonical surface")?)?;
    let unit_weights = [1., 1. + 5e-13, 1. - 5e-13, 1., 1., 1.];
    let unit = surface(&controls, &[2, 2], &[3, 3], Some(&unit_weights), None)?;
    emit_named_surface("canonical-surface-unit", unit.gw_nurb().ok_or("missing canonical surface")?)?;
    print_row("canonical-refusals", [
        curve(3, 1, &sites[..2], &[0., 1.], &[2], None, None).is_err(),
        curve(3, 1, &sites[..2], &[0., 1.], &[2, 1], None, None).is_err(),
        curve(3, 1, &sites[..2], &[0., 1.], &[i32::MAX as usize, 2], None, None).is_err(),
        curve(3, 1, &sites[..2], &[0., 1.], &[2, 2], Some(&[1.]), None).is_err(),
        surface(&controls, &[2, i32::MAX as usize], &[3, 3], None, None).is_err(),
        surface(&controls[..5], &[2, 2], &[3, 3], None, None).is_err(),
    ].map(|flag| f64::from(u8::from(flag))));

    for (key, spacing) in [("portable-spline-uniform", ParamMethod::Uniform), ("portable-spline-chord", ParamMethod::ChordLength),
        ("portable-spline-centripetal", ParamMethod::Centripetal)] {
        let mut result = create_curve_interp_points(&sites, spacing)?;
        emit_named_curve(key, result.get_or_create_gw_nurb()?)?;
    }
    let repeats = [sites[0], sites[0], sites[2], sites[3]];
    let mut repeated = create_curve_interp_points(&repeats, ParamMethod::Uniform)?;
    emit_named_curve("portable-spline-repeat", repeated.get_or_create_gw_nurb()?)?;
    let mut pair = [
        curve(3, 1, &sites[..2], &[-2., 3.], &[2, 2], None, None)?,
        curve(3, 2, &sites[1..], &[0., 0.43, 1.], &[3, 1, 3], Some(&weights[1..]), None)?,
    ];
    make_curves_compatible(&mut pair)?;
    emit_named_curve("portable-spline-compat-first", pair[0].get_or_create_gw_nurb()?)?;
    emit_named_curve("portable-spline-compat-second", pair[1].get_or_create_gw_nurb()?)?;
    let corner = Curve::from(curve(3, 1, &[Vec3::ZERO, Vec3::X, Vec3::new(1., 1., 0.)],
        &[0., 0.5, 1.], &[2, 1, 2], None, None)?);
    let kernel = Kernel::default();
    print_row("portable-spline-continuity", [evaluate_continuity(&kernel, &corner, 0.5)? as u8 as f64]);
    print_row("portable-spline-refusals", [
        create_curve_interp_points(&sites[..3], ParamMethod::Uniform).is_err(),
        create_curve_interp_points(&repeats, ParamMethod::ChordLength).is_err(),
        create_curve_interp_points(&repeats, ParamMethod::Centripetal).is_err(),
        make_curves_compatible(&mut pair[..1]).is_err(),
        evaluate_continuity(&kernel, &corner, 1.01).is_err(),
    ].map(|flag| f64::from(u8::from(flag))));
    Ok(())
}

fn points() -> [Vec3; 5] {
    [Vec3::ZERO, Vec3::new(1., 2., 0.4), Vec3::new(2.5, 1., -0.6), Vec3::new(3., -1., 1.7), Vec3::new(4., 0.3, 1.2)]
}

fn surface_points() -> Vec<Vec3> {
    (0..6).map(|i| Vec3::new(f64::from(i / 3), f64::from(i % 3), 0.3 * f64::from(i * i))).collect()
}

fn curve(dim: u64, degree: usize, controls: &[Vec3], knots: &[f64], multiplicities: &[usize],
    weights: Option<&[f64]>, trim: Option<Extent1d>) -> Result<BSplineCurve, solidcore::SolidError> {
    BSplineCurve::create_canonical(&CanonicalData {
        dim, degree, control_points: controls, form: BSplineCurveForm::Unspecified, knot_multiplicities: multiplicities,
        knots, knot_type: KnotType::Unspecified, weights, trim,
    })
}

fn surface(controls: &[Vec3], multiplicities_u: &[usize], multiplicities_v: &[usize], weights: Option<&[f64]>,
    domain: Option<Extent2d>) -> Result<BSplineSurface, solidcore::SolidError> {
    BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 1, v_degree: 2, control_points: controls, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: multiplicities_u, v_multiplicities: multiplicities_v, u_knots: &[0., 1.], v_knots: &[-2., 3.],
        knot_type: KnotType::Unspecified, weights, uv_domain: domain,
    })
}
