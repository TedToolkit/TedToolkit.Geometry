// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the span-local evaluator and rounding bound in nurbs/b_spline_curve/speed.rs.

use solidcore::{
    Kernel,
    curve::curve::Curve,
    geom::extent1d::Extent1d,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as Nurb, math::{CPoint, NOW}},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let controls = [[0., 0., 0.], [2., 1., 2.], [4., 0., 4.]];
    let knots = [0., 0., 0., 1., 1., 1.];
    emit("polynomial", &controls, None, &knots, 2, 0., 1.)?;
    let weights = [1., 0.75, 1.5];
    emit("rational", &controls, Some(&weights), &knots, 2, 0., 1.)?;
    let shift = 2.0_f64.powi(40);
    let shifted = controls.map(|[x, y, z]| [x + shift, y - shift, z + shift]);
    emit("translated-rational", &shifted, Some(&weights), &knots, 2, 0., 1.)?;
    let corner = [[0., 0., 0.], [1., 0., 0.], [1., 3., 0.]];
    let joint_knots = [0., 0., 0.5, 1., 1.];
    emit("knot-left", &corner, None, &joint_knots, 1, 0., 0.5)?;
    emit("knot-right", &corner, None, &joint_knots, 1, 0.5, 1.)?;
    emit("constant-rational", &[[4., -2., 1.]; 3], Some(&[1., 2., 4.]), &knots, 2, 0., 1.)?;
    emit_arc_lengths()?;
    Ok(())
}

fn emit_arc_lengths() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let polynomial = Nurb::new(vec![
        CPoint::new(0., 0., 0., NOW), CPoint::new(2., 0., 0., NOW), CPoint::new(2., 2., 0., NOW),
    ], 2, vec![0., 0., 0., 1., 1., 1.])?;
    let polynomial = Curve::from(BSplineCurve::from_nurb(polynomial, 3, false));
    let rational = Nurb::new(vec![
        CPoint::new(0., 0., 0., 1.), CPoint::new(0.75, 1.5, 0., 0.75),
        CPoint::new(3., 3., 0., 1.5), CPoint::new(3., 1., 1., 1.),
        CPoint::new(8., 0., 2., 2.),
    ], 2, vec![0., 0., 0., 0.4, 0.4, 1., 1., 1.])?;
    let rational = Curve::from(BSplineCurve::from_nurb(rational, 3, false));
    let line = Nurb::new(vec![CPoint::new(0., 0., 0., 1.), CPoint::new(10., 0., 0., 2.)],
        1, vec![0., 0., 1., 1.])?;
    let line = Curve::from(BSplineCurve::from_nurb(line, 3, false));
    for (name, curve, start, end, accuracy) in [
        ("arc-polynomial", &polynomial, 0., 1., 1e-10),
        ("arc-short", &polynomial, 0.25, 0.25 + 0.5e-12, 1e-10),
        ("arc-unresolved", &polynomial, 0., 1., 1e-18),
        ("arc-multispan", &rational, 0.125, 0.875, 1e-9),
        ("arc-multispan-left", &rational, 0.125, 0.4, 1e-9),
        ("arc-multispan-right", &rational, 0.4, 0.875, 1e-9),
        ("arc-linear-rational", &line, 0.125, 0.75, 1e-10),
    ] {
        let result = curve.length(&kernel, &Extent1d::from_min_max(start, end), accuracy);
        match result {
            Ok(value) => println!("{name}\t1\t{value:.17e}"),
            Err(error) if name == "arc-unresolved" => {
                assert!(error.to_string().contains("step_control"), "{error}");
                println!("{name}\t0\t0");
            },
            Err(error) => return Err(error.into()),
        }
    }
    Ok(())
}

fn emit(
    name: &str, points: &[[f64; 3]], weights: Option<&[f64]>, knots: &[f64],
    degree: usize, start: f64, end: f64,
) -> Result<(), Box<dyn Error>> {
    let controls = points.iter().enumerate().map(|(i, &[x, y, z])| {
        if let Some(weights) = weights {
            let w = weights[i];
            CPoint::new(x * w, y * w, z * w, w)
        } else {
            CPoint::new(x, y, z, NOW)
        }
    }).collect();
    let curve = BSplineCurve::from_nurb(Nurb::new(controls, degree, knots.to_vec())?, 3, false);
    let span = curve.span_speed(&Extent1d::from_min_max(start, end))?;
    if let Some(span) = span {
        print!("{name}\t0\t{:.17e}", span.rounding_bound());
        for coordinate in span.first_point() {
            print!("\t{coordinate:.17e}");
        }
        for parameter in [start, start + 0.375 * (end - start), end] {
            print!("\t{:.17e}", span.speed(parameter)?);
            if let Some(offset) = span.from_first_point(parameter)? {
                for coordinate in offset {
                    print!("\t{coordinate:.17e}");
                }
            }
        }
        println!();
    } else {
        println!("{name}\t1\t0");
    }
    Ok(())
}
