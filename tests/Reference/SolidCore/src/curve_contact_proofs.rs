// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the contact isolation and unique crossing certificates in curve/curve/p8.rs.

use solidcore::{
    Kernel, Vec3,
    curve::{curve::{Curve, p8::{curves_meet_at_most_once, touch_is_alone}}, line::Line},
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as Nurb, math::{CPoint, NOW}},
    primitive::api_curves::create_ellipse,
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let whole = (0., 1.);
    let line = |a, b| Curve::from(Line::from_points(a, b, 3));
    let horizontal = line(Vec3::ZERO, Vec3::new(1.,0.,0.));
    let vertical = line(Vec3::new(0.5,-1.,0.), Vec3::new(0.5,1.,0.));
    let reversed = line(Vec3::new(0.5,1.,0.), Vec3::new(0.5,-1.,0.));
    for (name, other) in [("crossing", &vertical), ("crossing-reversed", &reversed), ("coincident", &horizontal)] {
        println!("{name}\t{}", u8::from(curves_meet_at_most_once(&kernel, &horizontal, whole, other, whole)));
    }

    for (name, lift, curvature, weight, u) in [
        ("flat", 5e-13, 1e-12, 1., 0.5),
        ("bent", 1e-13, 1., 1., 0.5),
        ("rational-bent", 1e-13, 1., 0.75, 0.5),
        ("two-crossings", -0.015625, 1., 1., 0.625),
    ] {
        let controls = if weight == 1. {
            vec![CPoint::new(0., lift + 0.25 * curvature, 0., NOW),
                CPoint::new(0.5, lift - 0.25 * curvature, 0., NOW), CPoint::new(1., lift + 0.25 * curvature, 0., NOW)]
        } else {
            vec![CPoint::new(0., lift + 0.25 * curvature, 0., 1.),
                CPoint::new(0.5 * weight, lift * weight - 0.25 * curvature, 0., weight),
                CPoint::new(1., lift + 0.25 * curvature, 0., 1.)]
        };
        let curve = Curve::from(BSplineCurve::from_nurb(Nurb::new(controls, 2, vec![0.,0.,0.,1.,1.,1.])?, 3, false));
        let forward = touch_is_alone(&kernel, &horizontal, whole, &curve, whole, [u,u], 1e-5)?;
        let backward = touch_is_alone(&kernel, &curve, whole, &horizontal, whole, [u,u], 1e-5)?;
        println!("{name}\t{}\t{}", u8::from(forward), u8::from(backward));
    }

    let parabola = |points| Nurb::new(points, 2, vec![0.,0.,0.,1.,1.,1.])
        .map(|nurb| Curve::from(BSplineCurve::from_nurb(nurb, 3, false)));
    let floor = parabola(vec![CPoint::new(0.,0.,0.,NOW), CPoint::new(0.5,0.,0.,NOW), CPoint::new(1.,1.,0.,NOW)])?;
    let e = 5e-13;
    let above = parabola(vec![CPoint::new(0.,0.234375,e,NOW), CPoint::new(0.5,-0.265625,e,NOW), CPoint::new(1.,1.234375,e,NOW)])?;
    println!("two-meetings-within-zero\t{}\t{}",
        u8::from(curves_meet_at_most_once(&kernel, &floor, whole, &above, whole)),
        u8::from(curves_meet_at_most_once(&kernel, &above, whole, &floor, whole)));

    // Same x parameter, with a small linear separation and overlapping full-stretch cones.
    let tilted = parabola(vec![CPoint::new(0.,-0.01,0.,NOW), CPoint::new(0.5,0.,0.,NOW), CPoint::new(1.,1.01,0.,NOW)])?;
    let lifted = parabola(vec![CPoint::new(0.,0.,0.25,NOW), CPoint::new(0.5,0.,0.25,NOW), CPoint::new(1.,1.,0.25,NOW)])?;
    for (name, other) in [("subdivided-crossing", &tilted), ("subdivided-apart", &lifted)] {
        println!("{name}\t{}\t{}", u8::from(curves_meet_at_most_once(&kernel, &floor, whole, other, whole)),
            u8::from(curves_meet_at_most_once(&kernel, other, whole, &floor, whole)));
    }

    let a = create_ellipse(&kernel, Vec3::ZERO, 1., 1.)?;
    let b = create_ellipse(&kernel, Vec3::new(0.05,0.,0.), 1., 1.)?;
    let arc_a = (a.convert_t_from_step_to_nurbs(&kernel, 0.3)?, a.convert_t_from_step_to_nurbs(&kernel, 2.9)?);
    let arc_b = (b.convert_t_from_step_to_nurbs(&kernel, 0.4)?, b.convert_t_from_step_to_nurbs(&kernel, 2.6)?);
    let a = Curve::from(a);
    let b = Curve::from(b);
    let full_a = (a.natural_interval().min(), a.natural_interval().max());
    let full_b = (b.natural_interval().min(), b.natural_interval().max());
    for (name, range_a, range_b) in [("conic-single", arc_a, arc_b), ("conic-double", full_a, full_b)] {
        println!("{name}\t{}\t{}", u8::from(curves_meet_at_most_once(&kernel, &a, range_a, &b, range_b)),
            u8::from(curves_meet_at_most_once(&kernel, &b, range_b, &a, range_a)));
    }
    Ok(())
}
