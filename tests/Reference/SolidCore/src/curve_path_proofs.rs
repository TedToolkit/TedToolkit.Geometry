// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays speed bounds, acceleration bounds and curves_stay_within from curve/curve/p8.rs.

use solidcore::{
    Kernel, Vec3,
    curve::{curve::{Curve, p8::curves_stay_within}, line::Line},
    geom::extent1d::Extent1d,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as Nurb, math::{CPoint, NOW}},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let line = |start, end| Curve::from(Line::from_points(start, end, 3));
    let unit = line(Vec3::ZERO, Vec3::new(1., 0., 0.));
    let reverse = line(Vec3::new(1., 0., 0.), Vec3::ZERO);
    let quadratic = |points: &[[f64; 3]], knots: Vec<f64>| {
        let points = points.iter().map(|&[x,y,z]| CPoint::new(x, y, z, NOW)).collect();
        Curve::from(BSplineCurve::from_nurb(Nurb::new(points, 2, knots).unwrap(), 3, false))
    };
    let bezier = vec![0., 0., 0., 1., 1., 1.];
    let reparameterized = quadratic(&[[0.,0.,0.], [0.,0.,0.], [1.,0.,0.]], bezier.clone());
    let bowed = quadratic(&[[0.,0.,0.], [0.5,0.1,0.], [1.,0.,0.]], bezier.clone());
    let parabola = quadratic(&[[0.,0.,0.], [0.5,0.,0.], [1.,1.,0.]], bezier.clone());
    let c0 = quadratic(&[[0.,0.,0.], [0.5,0.,0.], [1.,0.,0.], [1.,1.,0.], [1.,2.,0.]],
        vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.]);
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let quarter = Nurb::new(vec![CPoint::new(1.,0.,0.,1.), CPoint::new(w,w,0.,w), CPoint::new(0.,1.,0.,1.)],
        2, bezier)?;
    let quarter = Curve::from(BSplineCurve::from_nurb(quarter, 3, false));

    let whole = Extent1d::from_min_max(0., 1.);
    let left = Extent1d::from_min_max(0., 0.5);
    for (name, curve, interval) in [
        ("parabola-bounds", &parabola, whole), ("rational-bounds", &quarter, whole),
        ("corner-bounds", &c0, whole), ("corner-left-bounds", &c0, left),
    ] {
        let speed = curve.speed_bound(&interval).unwrap();
        let acc = curve.accel_bound(&interval).unwrap_or(-1.);
        println!("{name}\t{speed:.17e}\t{acc:.17e}");
    }

    for (name, first, second, from, to, tolerance) in [
        ("reverse", &unit, &reverse, [0., 1.], [1., 0.], 1e-8),
        ("reparameterized", &unit, &reparameterized, [0., 0.], [1., 1.], 1e-2),
        ("bowed", &unit, &bowed, [0., 0.], [1., 1.], 1e-2),
        ("corner", &c0, &c0, [0., 0.], [1., 1.], 0.025),
        ("rational", &quarter, &quarter, [0., 0.], [1., 1.], 0.001),
    ] {
        let certified = curves_stay_within(&kernel, first, second, from, to, tolerance)?;
        println!("{name}\t{}", u8::from(certified));
    }
    Ok(())
}
