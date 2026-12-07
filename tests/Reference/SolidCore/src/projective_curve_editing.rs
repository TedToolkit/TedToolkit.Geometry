use std::error::Error;

use solidcore::nurbs::crv_basic::{Curve, curve_from_num_and_denom};
use solidcore::nurbs::funcs_basic::CurveFunction;
use solidcore::nurbs::geom::Interval;
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::nurbs::nurbs_crv::crv_eval;

use super::portable_sweep_faces::print_row;

const KNOTS: [f64; 7] = [0., 0., 0., 0.4, 1., 1., 1.];

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let mixed = Curve::new(vec![CPoint::new(1., -2., 3., 1.), CPoint::new(4., 2., 0., 0.),
        CPoint::new(2., 6., 1., -0.5), CPoint::new(0., 1., 2., 2.)], 2, KNOTS.to_vec())?;
    let (mut numerator, mut weight, mut direct_weight) = (None, None, None);
    mixed.num_and_denom(&mut numerator, &mut weight)?;
    mixed.denom_func(&mut direct_weight)?;
    assert!(weight == direct_weight);
    let numerator = numerator.ok_or("missing numerator")?;
    let weight = weight.ok_or("missing denominator")?;
    print_row("projective-edit-numerator", numerator.cpts().iter().flat_map(|p| [p.x, p.y, p.z]));
    print_row("projective-edit-weight", weight.values().iter().copied());
    let mut assembled = None;
    curve_from_num_and_denom(&numerator, Some(&weight), &mut assembled)?;
    emit("projective-edit-roundtrip", assembled.as_ref().ok_or("missing reconstructed curve")?);
    curve_from_num_and_denom(&numerator, None, &mut assembled)?;
    emit("projective-edit-polynomial", assembled.as_ref().ok_or("missing polynomial curve")?);
    print_row("projective-edit-refined", mixed.refine_to_knot_vector(&[0.2, 0.4, 0.7])?.iter().flat_map(|p| p.to_array()));

    let positive = Curve::new(vec![CPoint::new(0., 0., 0., 1.), CPoint::new(0.5, 1., -0.25, 0.5),
        CPoint::new(4., -2., 0., 2.), CPoint::new(12., 3., 6., 3.)], 2, KNOTS.to_vec())?;
    let projected = positive.reparam_rat(2., 0.25, 1., 1.)?;
    emit("projective-edit-fractional", &projected);
    let mut samples = Vec::new();
    for t in [0., 0.13, 0.4, 0.66, 1.] {
        let point = if t == 0. {
            projected.cpts()[0].to_euclid()
        } else if t == 1. {
            projected.cpts()[projected.n()].to_euclid()
        } else {
            crv_eval(&projected, (2.*t + 0.25) / (t + 1.), Side::Left)?
        };
        samples.extend(point.to_array());
    }
    print_row("projective-edit-samples", samples);

    let mut prescribed = positive.clone();
    prescribed.reparam_to_interval(Interval::new(-2., 3.))?;
    prescribed.reparam_end_weights(2., 4.)?;
    emit("projective-edit-end-weights", &prescribed);
    let mut equal = positive.clone();
    equal.reparam_weights(1.25, 2., 5.)?;
    emit("projective-edit-equal-weights", &equal);

    let incompatible = CurveFunction::new(vec![1., 2.], 1, vec![0., 0., 1., 1.])?;
    let mut output = None;
    print_row("projective-edit-refusals", [
        curve_from_num_and_denom(&numerator, Some(&incompatible), &mut output).is_err(),
        mixed.refine_to_knot_vector(&[0.]).is_err(),
        positive.reparam_rat(0., 1., 1., 0.).is_err(),
        positive.reparam_rat(-1., 0., 1., -0.4).is_err(),
    ].map(|flag| u8::from(flag) as f64));
    Ok(())
}

fn emit(key: &str, curve: &Curve) {
    let mut row = curve.knots().to_vec();
    for point in curve.cpts() {
        row.extend([point.x, point.y, point.z, if point.w == NOW { 1. } else { point.w }]);
    }
    print_row(key, row);
}
