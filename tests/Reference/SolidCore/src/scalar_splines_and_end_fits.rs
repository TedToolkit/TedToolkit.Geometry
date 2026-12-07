use std::error::Error;

use solidcore::Vec3;
use solidcore::nurbs::crv_fit::p1::ParamMethod;
use solidcore::nurbs::crv_fit::p4::approx_end_derivs;
use solidcore::nurbs::funcs_basic::{CurveFunction, SurfaceFunction};
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::nurbs_crv::crv_derivs;

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let quadratic = CurveFunction::new(vec![1., 0., 2.], 2, vec![0., 0., 0., 1., 1., 1.])?;
    let mut row = Vec::new();
    for u in [0., 0.25, 0.5, 1.] {
        row.push(quadratic.eval(u, Side::Left)?);
        row.extend(quadratic.derivs(u, Side::Left, 3)?);
    }
    print_row("scalar-curve-quadratic", row);

    let broken = CurveFunction::new(vec![1., -2., 3., 5.], 1, vec![0., 0., 0.5, 0.5, 1., 1.])?;
    let mut row = Vec::new();
    for side in [Side::Right, Side::Left] {
        row.push(broken.eval(0.5, side)?);
        row.extend(broken.derivs(0.5, side, 2)?);
    }
    print_row("scalar-curve-break", row);

    let unclamped = CurveFunction::new(vec![1., 2., 8., 16.], 2, vec![0., 1., 2., 3., 4., 5., 6.])?;
    let mut row = Vec::new();
    for u in [0., 0.5, 2., 2.5, 4., 5.5, 6.] {
        row.push(unclamped.eval(u, Side::Left)?);
        row.extend(unclamped.derivs(u, Side::Left, 2)?);
    }
    print_row("scalar-curve-unclamped", row);

    let surface = SurfaceFunction::new(vec![vec![1., -2.], vec![4., 8.]], 1, 1,
        vec![0., 0., 1., 1.], vec![2., 2., 5., 5.])?;
    let mut row = Vec::new();
    for u in [0., 0.23, 0.71, 1.] {
        for v in [2., 2.55, 4.2, 5.] {
            row.push(surface.eval(u, v, Side::Left, Side::Left)?);
        }
    }
    print_row("scalar-surface-bilinear", row);

    let steps = SurfaceFunction::new(vec![vec![1., 2., 3., 4.], vec![11., 12., 13., 14.]], 0, 1,
        vec![0., 0.5, 1.], vec![0., 0., 0.4, 0.4, 1., 1.])?;
    let mut row = Vec::new();
    for u_side in [Side::Right, Side::Left] {
        for v_side in [Side::Right, Side::Left] {
            row.push(steps.eval(0.5, 0.4, u_side, v_side)?);
        }
    }
    print_row("scalar-surface-breaks", row);

    let points: Vec<_> = (0..20).map(|i| {
        let q = f64::from(i) / 19.;
        let t = 1.5 * (0.4 * q + 0.6 * q * q);
        Vec3::new(t.cos(), t.sin(), 0.1 * t)
    }).collect();
    let mut repeated = points.clone();
    repeated[5] = repeated[4];
    let start = [Vec3::new(0., 1.4, 0.11), Vec3::new(-2., 0.25, 0.1)];
    let end = [Vec3::new(-1.3, 0.2, -0.05)];
    for (key, samples, count, method, left, right) in [
        ("uniform", &points, 8, ParamMethod::Uniform, &[][..], &[][..]),
        ("chord", &points, 7, ParamMethod::ChordLength, &start[..1], &end[..]),
        ("centripetal", &points, 8, ParamMethod::Centripetal, &start[..], &end[..]),
        ("no-free", &points, 4, ParamMethod::Uniform, &start[..1], &end[..]),
        ("repeated", &repeated, 7, ParamMethod::ChordLength, &start[..1], &end[..]),
    ] {
        let curve = approx_end_derivs(samples, left, right, count - 1, 3, method)?;
        let mut row = curve.knots().to_vec();
        for p in curve.cpts() {
            row.extend(p.to_euclid().to_array());
        }
        for t in [0., 0.17, 0.43, 0.8, 1.] {
            for value in crv_derivs(&curve, t, Side::Left, 2)? {
                row.extend(value.to_array());
            }
        }
        print_row(&format!("end-fit-{key}"), row);
    }

    print_row("end-fit-refusals", [
        approx_end_derivs(&[], &[], &[], 3, 3, ParamMethod::Uniform).is_err(),
        approx_end_derivs(&points, &[], &[], 2, 3, ParamMethod::Uniform).is_err(),
        approx_end_derivs(&points, &start, &end, 3, 3, ParamMethod::Uniform).is_err(),
    ].map(|value| u8::from(value) as f64));
    Ok(())
}
