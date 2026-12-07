// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays offset-curve knot filtering, evaluation, trim and reversal from curve/offset_curve.rs.

use solidcore::{
    Kernel, Vec3,
    curve::{curve::Curve, offset_curve::OffsetCurve},
    geom::extent1d::Extent1d,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as Nurb, math::{CPoint, NOW}},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let controls = [[0.,0.], [1.,0.], [2.,0.], [3.,0.], [4.,0.], [5.,0.]];
    let bezier = controls.iter().map(|&[x,y]| CPoint::new(x,y,0.,NOW)).collect();
    let spline = Nurb::new(bezier, 2, vec![0.,0.,0.,0.25,0.5,0.5,1.,1.,1.])?;
    let curve = Curve::from(BSplineCurve::from_nurb(spline, 3, false));
    let whole = Extent1d::from_min_max(0., 1.);
    let clipped = Extent1d::from_min_max(0.125, 0.75);
    let mut offset = OffsetCurve::new(3, curve, whole, Vec3::new(0., 0., 2.), 0.25, false)?;
    emit_knots("forward", &k, &offset, whole)?;
    offset.trim(&clipped, false)?;
    emit_knots("trimmed", &k, &offset, clipped)?;
    let _ = offset.reverse_parameterization(&clipped);
    emit_knots("reversed", &k, &offset, clipped)?;
    emit_knots("reversed-filter", &k, &offset, Extent1d::from_min_max(0.375, 0.625))?;

    let quadratic = Nurb::new(vec![CPoint::new(0., 0., 0., NOW), CPoint::new(0.5, 0., 0., NOW),
        CPoint::new(1., 1., 0., NOW)], 2, vec![0.,0.,0.,1.,1.,1.])?;
    let curve = Curve::from(BSplineCurve::from_nurb(quadratic, 3, false));
    let mut offset = OffsetCurve::new(3, curve, whole, Vec3::new(0., 0., 1.), 0.25, false)?;
    emit_jet("jet-forward", &k, &offset, 0.375)?;
    let _ = offset.reverse_parameterization(&whole);
    emit_jet("jet-reversed", &k, &offset, 0.625)?;
    Ok(())
}

fn emit_knots(name: &str, k: &Kernel, offset: &OffsetCurve, range: Extent1d) -> Result<(), Box<dyn Error>> {
    let (knots, multiplicities) = offset.knots(k, Some(&range))?;
    print!("{name}");
    for (parameter, multiplicity) in knots.into_iter().zip(multiplicities) {
        print!("\t{parameter:.17e}\t{multiplicity}");
    }
    println!();
    Ok(())
}

fn emit_jet(name: &str, k: &Kernel, offset: &OffsetCurve, parameter: f64) -> Result<(), Box<dyn Error>> {
    print!("{name}");
    for value in offset.evaluate(k, parameter, 2, false, false)? {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", value.x, value.y, value.z);
    }
    println!();
    Ok(())
}
