// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::form_fill::{TensorBasis, coons, duffy_triangle, guide_regularization, rechart::point, triangle_parameters};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn main() {
    coons_cases();
    tensor_rows();
    triangle();
}

fn coons_cases() {
    row("guide", [
        guide_regularization([[0.; 3]].into_iter(), std::iter::empty(), 0.001),
        guide_regularization([[0.; 3]].into_iter(), [[3000., 4000., 0.]].into_iter(), 0.001),
        guide_regularization([[200., -100., 0.], [300., 0., 200.]].into_iter(),
            [[0., 500., 50.], [100., 100., -50.]].into_iter(), 0.0005),
        guide_regularization([[1., 2., 3.]].into_iter(), [[1., 2., 3.]].into_iter(), 1e-5),
        guide_regularization([[0.; 3]].into_iter(), [[1e200, 0., 0.]].into_iter(), 0.001),
    ]);

    let quadratic = [0., 0., 0., 1., 1., 1.];
    let cubic = [0., 0., 0., 0., 1., 1., 1., 1.];
    let coordinate = [0., 1. / 3., 2. / 3., 1.];
    let bottom = coordinate.map(|x| [x, 0., 0., 1.]);
    let top = coordinate.map(|x| [x, 1., x, 1.]);
    let left = coordinate.map(|y| [0., y, 0., 1.]);
    let right = coordinate.map(|y| [1., y, y, 1.]);
    let patch = coons([3, 3], [&cubic; 2], [&bottom, &top, &left, &right]).unwrap();
    row("coons-poly", [f64::from(patch.rational)].into_iter().chain(patch.points.into_iter().zip(patch.weights)
        .flat_map(|([x, y, z], w)| [x, y, z, w])));

    let u = [0., 0., 0., 0.4, 1., 1., 1.];
    let bottom = [[0., 0., 0., 1.], [0.4, 0.1, 0.2, 0.8], [1.4, -0.1, 0.4, 1.2], [2., 0., 0., 1.]];
    let top = [[0., 1.5, 0.1, 1.], [0.4, 1.4, 0.7, 0.9], [1.2, 1.3, 0.55, 1.15], [2., 1.5, 0.7, 1.]];
    let left = [[2e-10, 0., 0., 1. + 4e-15], [-0.3, 0.74, 0.42, 1.15], top[0]];
    let right = [bottom[3], [2.1, 0.65, -0.2, 0.9], top[3]];
    let patch = coons([2, 2], [&u, &quadratic], [&bottom, &top, &left, &right]).unwrap();
    row("coons-rational", [f64::from(patch.rational)].into_iter().chain(patch.points.into_iter().zip(patch.weights)
        .flat_map(|([x, y, z], w)| [x, y, z, w])));

    let mut bad_corner = left;
    bad_corner[0][0] = 1e-7;
    let mut invalid_weight = left;
    invalid_weight[0][3] = 0.;
    let thin = [[0., 0., 0., 1.], [0., 0., 0., 0.1], [0., 0., 0., 1.]];
    row("coons-refusals", [
        coons([2, 2], [&u, &quadratic], [&bottom[..3], &top, &left, &right]).is_err(),
        coons([2, 2], [&u, &quadratic], [&bottom, &top, &bad_corner, &right]).is_err(),
        coons([2, 2], [&u, &quadratic], [&bottom, &top, &invalid_weight, &right]).is_err(),
        coons([2, 2], [&u.map(|x| 2. + x), &quadratic], [&bottom, &top, &left, &right]).is_err(),
        coons([2, 2], [&quadratic; 2], [&thin; 4]).is_err(),
    ].map(f64::from));
}

fn tensor_rows() {
    let knots = [vec![0., 0., 0., 0.45, 0.45, 1., 1., 1.], vec![-1., -1., -1., 0.6, 2., 2., 2.]];
    let weights = (0..4).flat_map(|j| (0..5).map(move |i| 1. + 0.1 * f64::from((i + 2 * j) % 4))).collect::<Vec<_>>();
    let points = (0..4).flat_map(|j| (0..5).map(move |i| {
        let x = f64::from(i);
        let y = f64::from(j);
        [x, y, 0.11 * x * y + 0.04 * y * y]
    })).collect::<Vec<_>>();
    let coordinates = |point: &[f64; 3]| *point;
    let rational = TensorBasis::new([2, 2], knots.clone(), weights.clone()).unwrap();
    let polynomial = TensorBasis::new([2, 2], knots.clone(), vec![1.; weights.len()]).unwrap();
    for (key, uv, orders, left) in [
        ("point", [0.35, 0.4], [0, 0], [false, false]), ("mixed-fifth", [0.75, 1.4], [3, 2], [false, false]),
        ("knot-left", [0.45, 0.6], [2, 2], [true, true]), ("knot-right", [0.45, 0.6], [2, 2], [false, false]),
        ("clamped", [-0.5, 4.], [1, 1], [true, false]), ("poly-fifth", [0.2, 0.8], [1, 4], [false, false]),
    ] {
        let basis = if key == "poly-fifth" { &polynomial } else { &rational };
        let terms = basis.row(uv, orders, left).unwrap();
        let value = basis.apply(&points, &terms, coordinates).unwrap();
        row(&format!("row-{key}"), terms.into_iter().flat_map(|(i, j, c)| [i as f64, j as f64, c]));
        row(&format!("applied-{key}"), value);
    }
    row("normal", rational.normal(&points, [0.53, 0.7], coordinates).unwrap());
    row("weights", [rational.weight(1, 2).unwrap(), rational.weight(4, 0).unwrap()]);
    let tiny = points.iter().map(|point| point.map(|coordinate| coordinate * 1e-8)).collect::<Vec<_>>();
    row("tensor-refusals", [
        rational.normal(&tiny, [0.53, 0.7], coordinates).is_none(),
        rational.row([0.5, 0.5], [3, 3], [false, false]).is_err(),
        rational.row([f64::INFINITY, 0.5], [0, 0], [false, false]).is_err(),
        rational.apply(&points, &[(5, 0, 1.)], coordinates).is_err(),
        rational.apply(&points[..19], &[(0, 0, 1.)], coordinates).is_err(),
        rational.weight(0, 4).is_none(),
        TensorBasis::new([2, 2], knots, weights[..18].to_vec()).is_err(),
    ].map(f64::from));
}

fn triangle() {
    let (p, q) = (2, 1);
    let ku = [-2., -2., -2., 3., 3., 3.];
    let kv = [4., 4., 6., 6.];
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let bottom = [[1., 0., 0., 1.], [w, w, 0., w], [0., 1., 0., 1.]];
    let top = bottom.map(|[x, y, _, w]| [x, y, 2. * w, w]);
    let controls = [bottom, top].concat();
    for (key, corners) in [("base", [0, 1, 2]), ("rotated", [2, 3, 0]), ("upper", [3, 0, 2])] {
        row(&format!("triangle-parameters-{key}"), triangle_parameters([[-2., 3.], [4., 6.]], corners).unwrap().into_iter().flatten());
        let tensor = duffy_triangle([p, q], [&ku, &kv], &controls, corners).unwrap();
        let positions = [[0.0, 0.3], [0.27, 0.17], [0.71, 0.62], [1.0, 0.44], [1.0, 1.0]];
        row(&format!("triangle-points-{key}"), positions.into_iter().flat_map(|uv|
            <[f64; 3]>::from(point(tensor.degree, &tensor.knots, [4, 4], &tensor.controls, uv, |h| *h).unwrap())));
        row(&format!("triangle-controls-{key}"), tensor.controls.into_iter().flatten());
    }
    let mut invalid = controls.clone();
    invalid[0][3] = 0.;
    row("triangle-refusals", [
        duffy_triangle([p, q], [&ku, &kv], &controls, [0, 2, 1]).is_err(),
        duffy_triangle([p, q], [&ku, &kv], &controls, [0, 0, 1]).is_err(),
        duffy_triangle([p, q], [&ku, &kv], &invalid, [0, 1, 2]).is_err(),
        duffy_triangle([p, q], [&[0., 0., 0., 0.3, 1., 1., 1.], &kv], &controls, [0, 1, 2]).is_err(),
        triangle_parameters([[3., -2.], [4., 6.]], [0, 1, 2]).is_err(),
        triangle_parameters([[-2., 3.], [4., 6.]], [0, 1, 4]).is_err(),
    ].map(f64::from));
}
