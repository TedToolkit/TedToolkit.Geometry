// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the pinned tooth-spline primitives and the native B-spline jets they enclose.

use solidcore::{Vec3, nurbs::{crv_basic::Curve, knots::Side, math::{CPoint, NOW}, nurbs_crv::crv_derivs_into}, teeth::bspline};

fn row(key: &str, observations: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for observation in observations {
        print!("\t{observation:.17e}");
    }
    println!();
}

fn curve(key: &str, degree: usize, knots: &[f64], controls: &[[f64; 2]], samples: &[f64]) {
    let (from, to) = bspline::range(degree, knots, controls).unwrap();
    row(&format!("{key}-domain"), [from, to].into_iter().chain(bspline::breaks(degree, knots, controls).unwrap()));
    row(&format!("{key}-points"), samples.iter().flat_map(|&u| bspline::point(degree, knots, controls, u).unwrap()));
}

fn jets(key: &str, degree: usize, knots: &[f64], controls: &[[f64; 2]], from: f64, to: f64) {
    let spline = Curve::new(controls.iter().map(|&[x, y]| CPoint::new(x, y, 0., NOW)).collect(), degree, knots.to_vec()).unwrap();
    let mut values = Vec::new();
    for i in 1..16 {
        let u = from + (to - from) * f64::from(i) / 16.;
        let mut result = [Vec3::ZERO; 3];
        crv_derivs_into(&spline, u, Side::Left, &mut result).unwrap();
        values.extend([u, result[0].x, result[0].y, result[1].x, result[1].y, result[2].x, result[2].y]);
    }
    row(key, values);
}

fn main() {
    let cubic = [[0., 1.], [1., 2.], [3., -1.], [4., 8.], [6., 4.], [8., 7.]];
    let knots = [0., 0., 0., 0., 1., 1., 2., 2., 2., 2.];
    curve("clamped", 3, &knots, &cubic, &[f64::NEG_INFINITY, 0., 0.5, 1., 1.5, 2., f64::INFINITY]);
    jets("cubic-span", 3, &knots, &cubic, 0., 1.);
    jets("cubic-stretch", 3, &knots, &cubic, 0.2, 0.35);
    jets("cubic-second-span", 3, &knots, &cubic, 1., 2.);

    let quadratic = [[0., 0.], [3., -2.], [4., 5.], [8., 9.]];
    curve("unclamped", 2, &[-2., -1., 0., 1., 2., 3., 4.], &quadratic, &[-1., 0., 0.75, 1., 2., 3.]);
    curve("overfull-end", 2, &[0., 0., 0., 0., 1., 1., 1.], &quadratic, &[0., 0.5, 1.]);
    curve("multiple-knot", 2, &[0., 0., 0., 1., 1., 2., 2., 2.], &cubic[..5], &[0., 0.5, 1., 1.5, 2.]);

    let line = [[2., 3.], [4., -2.]];
    jets("linear-span", 1, &[0., 0., 2., 2.], &line, 0., 2.);
    row("refusals", [
        bspline::range(0, &[0., 1., 2.], &line).is_err(),
        bspline::range(1, &[0., 0., 2.], &line).is_err(),
        bspline::range(1, &[0., 1., 0., 2.], &line).is_err(),
        bspline::range(1, &[0., 1., 1., 2.], &line).is_err(),
        bspline::range(2, &[0., 0., 0., 1., 1., 1., 2., 2., 2.], &cubic).is_err(),
        bspline::range(1, &[0., 0., 2., 2.], &[[2., 3.], [f64::NAN, -2.]]).is_err(),
        bspline::point(1, &[0., 0., 2., 2.], &line, f64::NAN).is_err(),
        bspline::point(1, &[0., 0., 1e-26, 1e-26], &line, 0.5e-26).is_err(),
    ].map(|value| if value { 1. } else { 0. }));

    let degree = bspline::MAX_DEGREE;
    let controls = (0..=degree).map(|i| { let x = i as f64; [x, x * x] }).collect::<Vec<_>>();
    let knots = [vec![0.; degree + 1], vec![1.; degree + 1]].concat();
    curve("maximum-degree", degree, &knots, &controls, &[0., 0.5, 1.]);
    jets("maximum-degree-span", degree, &knots, &controls, 0., 1.);
}
