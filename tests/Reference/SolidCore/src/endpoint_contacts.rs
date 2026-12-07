// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises Curve::global_curve_intersect and its endpoint contact refinement in curve/curve/p8.rs.

use solidcore::{
    Kernel, Vec3,
    curve::{curve::{Curve, p8::CurveIntersectOptions}, line::Line},
    geom::{extent1d::Extent1d, solution_array::SolutionType},
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as Nurb, math::{CPoint, NOW}},
    surface::surface::p4::NoObject,
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let first = Curve::from(Line::from_points(Vec3::ZERO, Vec3::new(1., 0., 0.), 3));
    let spline = Nurb::new(vec![
        CPoint::new(0., 0.0625, 0., NOW),
        CPoint::new(0.5, -0.1875, 0., NOW),
        CPoint::new(1., 0.5625, 0., NOW),
    ], 2, vec![0., 0., 0., 1., 1., 1.])?;
    let second = Curve::from(BSplineCurve::from_nurb(spline, 3, false));
    let clipped = Extent1d::from_min_max(0.22, 0.9);
    let whole = Extent1d::from_min_max(0., 1.);
    let separated = Extent1d::from_min_max(0.15, 0.9);
    for (name, a, a_range, b, b_range) in [
        ("first-endpoint", &first, clipped, &second, whole),
        ("second-endpoint", &second, whole, &first, clipped),
        ("endpoint-outside-tolerance", &first, separated, &second, whole),
    ] {
        let hits = a.global_curve_intersect::<NoObject>(&k, &a_range, b, &b_range, 1e-3, &CurveIntersectOptions::default())?;
        print!("{name}\t{}", hits.len());
        for hit in hits.as_slice() {
            print!("\t{}\t{:.17e}\t{:.17e}\t{:.17e}", u8::from(hit.solution_type == SolutionType::SingleValue),
                hit.start.parameters[0], hit.start.parameters[1], hit.start.solution_value);
            if hit.solution_type == SolutionType::RangeOfValues {
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", hit.end.parameters[0], hit.end.parameters[1], hit.end.solution_value);
            }
        }
        println!();
    }
    Ok(())
}
