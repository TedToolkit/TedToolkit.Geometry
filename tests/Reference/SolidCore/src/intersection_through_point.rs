// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Drives the cubic intersection edit in nurbs/b_spline_curve_n_lib.rs.

use solidcore::{
    Kernel,
    geom::extent2d::Extent2d,
    math::{Vec2, Vec3},
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve, math::{CPoint, NOW}},
    surface::{plane::Plane, surface::Surface},
};

fn main() -> solidcore::Result<()> {
    let kernel = Kernel::default();
    for (name, spans, seed, point, tangent) in [
        ("middle", 1, 0.45, Vec3::new(0.45, 0.1, 0.), Some(Vec3::new(1., 0.2, 0.))),
        ("interior-low", 3, 0.9996, Vec3::new(1.0001, 0.12, 0.), None),
        ("interior-high", 3, 1.0004, Vec3::new(1.0001, 0.12, 0.), None),
        ("near-start", 1, 0.0001, Vec3::new(-0.002, 0.06, 0.), None),
        ("before-near", 1, -0.0001, Vec3::new(-0.002, 0.06, 0.), None),
        ("near-end", 1, 0.9998, Vec3::new(1.004, 0.06, 0.), None),
        ("after-near", 1, 1.0002, Vec3::new(1.004, 0.06, 0.), None),
        ("extend-start", 1, -0.2, Vec3::new(-0.18, 0.02, 0.), None),
        ("extend-end", 1, 1.2, Vec3::new(1.18, 0.02, 0.), None),
        ("local", 4, 1.35, Vec3::new(1.35, -0.06, 0.), None),
        ("rational", 1, 0.45, Vec3::new(0.55, 0.1, 0.), None),
    ] {
        let mut curve = line(spans, 1., name == "rational", 3)?;
        let mut t = seed;
        match curve.set_intersection_curve_through_point::<Surface>(
            &kernel, &mut t, point, tangent, &mut [], &[], &[], 0.001,
        ) {
            Ok(true) => capture(name, t, &curve)?,
            Ok(false) => println!("{name}\t0"),
            Err(_) => println!("{name}\t-1"),
        }
    }
    let chart = Extent2d::from_bounds(-2., -2., 3., 3.);
    for (name, scale) in [("paired", 1.), ("scaled-pair", 2.)] {
        let surfaces = [
            Surface::from(Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1., 1.), &chart)),
            Surface::from(Plane::new(Vec3::ZERO, Vec3::X, Vec3::Z, Vec2::new(scale, 1.), &chart)),
        ];
        let mut curve = line(1, 1., false, 3)?;
        let mut uv = [line(1, 1., false, 2)?, line(1, 1. / scale, false, 2)?];
        let mut t = 0.4;
        let point = Vec3::new(0.47, 0., 0.);
        assert!(curve.set_intersection_curve_through_point(&kernel, &mut t, point, Some(Vec3::X), &mut uv,
            &surfaces, &[Some(Vec2::new(0.47, 0.)), Some(Vec2::new(0.47 / scale, 0.))], 0.001)?);
        capture(&format!("{name}-spatial"), t, &curve)?;
        capture(&format!("{name}-first"), t, &uv[0])?;
        capture(&format!("{name}-second"), t, &uv[1])?;
    }
    Ok(())
}

fn line(spans: usize, scale: f64, rational: bool, dimension: u64) -> solidcore::Result<BSplineCurve> {
    let points = (0..=3 * spans).map(|i| {
        let point = Vec3::new(i as f64 / 3. * scale, 0., 0.);
        let weight = if rational { [0.5, 0.7, 1.4, 2.][i] } else { NOW };
        CPoint::weighted(point, weight)
    }).collect();
    let mut knots = vec![0.; 4];
    for i in 1..spans {
        knots.extend([i as f64; 3]);
    }
    knots.extend([spans as f64; 4]);
    Ok(BSplineCurve::from_nurb(Curve::new(points, 3, knots)?, dimension, false))
}

fn capture(name: &str, t: f64, curve: &BSplineCurve) -> solidcore::Result<()> {
    let data = curve.canonical()?;
    print!("{name}\t1\t{t:.17e}\t{}\t{}", data.control_points.len(), data.knots.len());
    for (&knot, &count) in data.knots.iter().zip(&data.knot_multiplicities) {
        print!("\t{knot:.17e}\t{count}");
    }
    for (i, p) in data.control_points.iter().enumerate() {
        let weight = data.weights.get(i).copied().unwrap_or(1.);
        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{weight:.17e}", p.x, p.y, p.z);
    }
    println!();
    Ok(())
}
