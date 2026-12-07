use std::error::Error;

use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::funcs_basic::CurveFunction;
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::CPoint;

use super::portable_sweep_faces::print_row;

const SAMPLES: [f64; 9] = [0., 0.11, 0.22, 0.3, 0.4, 0.6, 0.72, 0.83, 1.];

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let base = scalar(3, &[1., -2., 3., 0.5, 4.], &[0., 0., 0., 0., 0.4, 1., 1., 1., 1.])?;
    emit_scalar("scalar-edit-refine", &base.refine(&[0.2, 0.4, 0.7, 0.7])?)?;
    emit_scalar("scalar-edit-first", &base.deriv(1)?)?;
    emit_scalar("scalar-edit-second", &base.deriv(2)?)?;
    let broken = scalar(1, &[1., 2., 3., 5.], &[0., 0., 0.4, 0.4, 1., 1.])?;
    let mut high = scalar(9, &[1.; 10], &[vec![0.; 10], vec![1.; 10]].concat())?;
    let mut other = high.clone();
    print_row("scalar-edit-refusals", [base.refine(&[0., 0.2]).is_err(), base.deriv(4).is_err(),
        broken.deriv(1).is_err(), high.multiply_func(&mut other).is_err()].map(|flag| u8::from(flag) as f64));

    let mut left = scalar(2, &[1., -2., 3., 0.5], &[0., 0., 0., 0.3, 1., 1., 1.])?;
    let mut right = scalar(3, &[2., 1., -1., 0.25, 3.], &[0., 0., 0., 0., 0.6, 1., 1., 1., 1.])?;
    emit_scalar("scalar-product-multi", &left.multiply_func(&mut right)?)?;
    let mut right = scalar(3, &[2., 1., -1., 0.25, 3., -0.6], &[0., 0., 0., 0., 0.4, 0.72, 1., 1., 1., 1.])?;
    emit_scalar("scalar-product-smooth", &base.clone().multiply_func(&mut right)?)?;
    let mut left = scalar(2, &[1., 2., 0.], &[0., 0., 0., 2., 2., 2.])?;
    let mut right = scalar(1, &[1., 3.], &[0., 0., 1., 1.])?;
    emit_scalar("scalar-product-rescaled", &left.multiply_func(&mut right)?)?;
    let mut constant = scalar(0, &[2.], &[0., 1.])?;
    let mut right = scalar(1, &[1., 3.], &[5., 5., 6., 6.])?;
    emit_scalar("scalar-product-constant", &constant.multiply_func(&mut right)?)?;

    let mut factor = scalar(2, &[1., 2., 0.5], &[0., 0., 0., 1., 1., 1.])?;
    let mut curve = Curve::new(vec![CPoint::new(0., 0., 0., 1.), CPoint::new(2., 2., 2., 2.),
        CPoint::new(3., 0., 1., 1.), CPoint::new(4., 1., 0., 1.)], 2, vec![0., 0., 0., 0.5, 1., 1., 1.])?;
    for (key, result) in [("numerator", factor.multiply_crv(&mut curve.clone())?),
        ("homogeneous", factor.multiply_crv_4d(&mut curve)?)] {
        let values = result.knots().iter().copied().chain(result.cpts().iter().flat_map(|cp| cp.to_array()));
        print_row(&format!("scalar-product-{key}"), values);
    }
    Ok(())
}

fn scalar(degree: usize, controls: &[f64], knots: &[f64]) -> Result<CurveFunction, Box<dyn Error>> {
    Ok(CurveFunction::new(controls.to_vec(), degree, knots.to_vec())?)
}

fn emit_scalar(key: &str, function: &CurveFunction) -> Result<(), Box<dyn Error>> {
    let knots = function.knots();
    let lo = knots[0];
    let hi = knots[knots.len() - 1];
    let mut row = knots.to_vec();
    row.extend(function.values());
    for t in SAMPLES {
        row.push(function.eval(lo + (hi - lo) * t, Side::Left)?);
    }
    print_row(key, row);
    Ok(())
}
