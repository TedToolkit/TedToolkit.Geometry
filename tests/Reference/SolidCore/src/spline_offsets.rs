use std::error::Error;

use solidcore::Vec3;
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::crv_fit::p1::ParamMethod;
use solidcore::nurbs::crv_offset::OffsetParam;
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::nurbs::srf_basic::Surface;

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let line = Curve::new(vec![CPoint::from_point(Vec3::ZERO), CPoint::from_point(Vec3::new(2., 0., 0.))],
        1, vec![0., 0., 1., 1.])?;
    let line = line.offset_pt_sampling(Vec3::Z, 0.5, 3, false, OffsetParam::Inherited, 1e-4)?;
    emit_endpoints("offset-line", &line)?;
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let arc = Curve::new(vec![CPoint::new(1., 0., 0., 1.), CPoint::new(w, w, 0., w), CPoint::new(0., 1., 0., 1.)],
        2, vec![0., 0., 0., 1., 1., 1.])?;
    for (key, degree, d) in [("offset-arc-quadratic", 3, 0.3), ("offset-arc-quartic", 4, -0.3), ("offset-arc-quintic", 5, 0.3)] {
        let result = arc.offset_pt_sampling(Vec3::Z, d, degree, false, OffsetParam::Inherited, 1e-4)?;
        emit_endpoints(key, &result)?;
    }

    let cubic = Curve::new(vec![CPoint::new(0., 0., 0., NOW), CPoint::new(1., 2., 0., NOW), CPoint::new(3., -1., 0., NOW),
        CPoint::new(4., 1., 0., NOW), CPoint::new(6., 0.5, 0., NOW)], 3, vec![-2., -2., -2., -2., 0.5, 3., 3., 3., 3.])?;
    for (key, mode, tangent, degree) in [
        ("offset-free-inherited", OffsetParam::Inherited, false, 3),
        ("offset-free-inherited-tangent", OffsetParam::Inherited, true, 2),
        ("offset-free-chord", OffsetParam::Fit(ParamMethod::ChordLength), true, 3),
        ("offset-free-uniform", OffsetParam::Fit(ParamMethod::Uniform), false, 3),
        ("offset-free-centripetal", OffsetParam::Fit(ParamMethod::Centripetal), false, 3),
    ] {
        let result = cubic.offset_pt_sampling(Vec3::Z, 0.1, degree, tangent, mode, 1e-4)?;
        let (lo, hi) = result.param_bounds();
        let mut row = vec![lo, hi];
        for t in [-2., -1.1, 0.5, 1.85, 3.] {
            row.extend(result.eval(t, Side::Left)?.to_array());
        }
        row.extend(result.derivs(lo, Side::Left, 1)?[1].to_array());
        row.extend(result.derivs(hi, Side::Left, 1)?[1].to_array());
        print_row(key, row);
    }
    print_row("offset-curve-refusals", [
        cubic.offset_pt_sampling(Vec3::ZERO, 0.1, 3, false, OffsetParam::Inherited, 1e-4).is_err(),
        cubic.offset_pt_sampling(Vec3::Z, 0.1, 3, false, OffsetParam::Inherited, 0.).is_err(),
        cubic.offset_pt_sampling(Vec3::Z, 0.1, 3, false, OffsetParam::Inherited, 1e-20).is_err(),
    ].map(|flag| f64::from(u8::from(flag))));

    let plane = grid(false)?;
    let saddle = grid(true)?;
    for (key, source, distance, mode) in [
        ("offset-surface-plane", &plane, 0.5, OffsetParam::Inherited),
        ("offset-surface-plane-refit", &plane, 0.5, OffsetParam::Fit(ParamMethod::ChordLength)),
        ("offset-surface-free", &saddle, 0.25, OffsetParam::Inherited),
    ] {
        let result = source.offset(distance, 3, 3, mode, 1e-6, 1e-4)?;
        let (p, q) = result.degrees();
        let mut row = vec![p as f64, q as f64];
        for (u, v) in [(0., 0.), (0.27, 0.18), (0.55, 0.6), (0.85, 0.31), (1., 1.)] {
            let point = result.eval(u, v, Side::Left, Side::Left)?;
            row.extend(point.to_array());
        }
        print_row(key, row);
    }
    Ok(())
}

fn emit_endpoints(key: &str, curve: &Curve) -> solidcore::error::Result<()> {
    let (lo, hi) = curve.param_bounds();
    let a = curve.eval(lo, Side::Left)?;
    let b = curve.eval(hi, Side::Left)?;
    print_row(key, [curve.degree() as f64].into_iter().chain(a.to_array()).chain(b.to_array()));
    Ok(())
}

fn grid(curved: bool) -> solidcore::error::Result<Surface> {
    let points = (0..4).map(|i| (0..4).map(|j| {
        let (x, y) = (f64::from(i), f64::from(j));
        let z = if curved { 0.2 * x * x - 0.1 * y * y + 0.05 * x * y } else { 0. };
        CPoint::new(x, y, z, NOW)
    }).collect()).collect();
    let knots = vec![0., 0., 0., 0., 1., 1., 1., 1.];
    Surface::new(points, 3, 3, knots.clone(), knots)
}
