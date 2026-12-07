// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::geom::spline_space as kernel;
use solidcore_ops::spline_space::{Cond, Interpolant, MAX_SPACE_DIMENSION, Space, SplineFailure, embed};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn raw(a: f64) -> [f64; 4] {
    [a, 2. * a, -a, a - 1.]
}

fn main() {
    basis_and_embedding();
    interpolation();
    monotone();
}

fn basis_and_embedding() {
    let space = Space::new(3, vec![0., 0., 0., 0., 0.4, 0.4, 0.8, 1., 1., 1., 1.]).unwrap();
    let controls = (0..space.count()).map(|i| raw(i as f64 - 2.)).collect::<Vec<_>>();
    for (key, t, derivative, left) in [("below", -0.2, 0, true), ("start", 0., 2, false),
        ("knot-left", 0.4, 2, true), ("knot-right", 0.4, 2, false), ("middle", 0.59, 1, false),
        ("above", 2., 1, false), ("above-degree", 0.8, usize::MAX, false)] {
        let (first, basis) = if left { space.basis_left(t, derivative) } else { space.basis(t, derivative) }.unwrap();
        row(&format!("basis-{key}"), [first as f64].into_iter().chain(basis));
        row(&format!("eval-{key}"), space.eval(&controls, t, derivative, |p| *p).unwrap());
    }
    let refined = space.refined(&[0.15, 0.8, 0.95, 0.15, -1., 1., f64::NAN]).unwrap();
    row("refined", refined.knots().iter().copied());
    row("embedded", embed(&space, &controls, &refined).unwrap().into_iter().flatten());
    let repeated = Space::new(3, vec![0., 0., 0., 0., 0.4, 0.4, 0.4, 0.7, 0.8, 1., 1., 1., 1.]).unwrap();
    row("repeated-insertion", embed(&space, &controls, &repeated).unwrap().into_iter().flatten());
    let polynomial = Space::polynomial(2, -1., 1.).unwrap();
    let contained = Space::with_breaks(5, &[-1., -0.2, 0.45, 1.]).unwrap();
    let source = [raw(1.), raw(-2.), raw(3.)];
    row("elevated", embed(&polynomial, &source, &contained).unwrap().into_iter().flatten());
    let small = Space::polynomial(1, 0., 1.).unwrap();
    let smallest = Space::with_breaks(1, &[0., 1. - f64::EPSILON / 2., 1.]).unwrap();
    let source = [[-2e16, 0., 0., 1e16], [0., 0., 0., 0.]];
    row("near-end", embed(&small, &source, &smallest).unwrap().into_iter().flatten());
    let bad = Space::with_breaks(3, &[0., 0.4, 0.8, 1.]).unwrap();
    let bad_degree = Space::with_breaks(4, &[0., 0.4, 0.8, 1.]).unwrap();
    row("space-refusals", [
        Space::polynomial(17, 0., 1.).unwrap_err() == SplineFailure::UnsupportedDegree,
        Space::with_breaks(1, &vec![0.; MAX_SPACE_DIMENSION + 1]).unwrap_err() == SplineFailure::TooLarge,
        Space::new(3, vec![0., 0., 0., 0., f64::NAN, 1., 1., 1., 1.]).unwrap_err() == SplineFailure::InvalidKnots,
        embed(&space, &controls, &bad).unwrap_err() == SplineFailure::InvalidKnots,
        embed(&space, &controls, &bad_degree).unwrap_err() == SplineFailure::UnsupportedDegree,
        embed(&small, &source[..1], &smallest).unwrap_err() == SplineFailure::InvalidCount,
    ].map(f64::from));
}

fn interpolation() {
    let conditions = vec![Cond { t: 3., der: 1 }, Cond { t: 1., der: 0 }, Cond { t: 3., der: 0 }, Cond { t: 1., der: 1 }];
    let fit = Interpolant::lowest(conditions, 1., 3.).unwrap();
    let data = [raw(-0.5), raw(2.), raw(5.), raw(1.5)];
    row("hermite", fit.fit(&data).unwrap().into_iter().flatten());
    row("hermite-reuse", fit.fit(&data.map(|row| row.map(|x| -3. * x))).unwrap().into_iter().flatten());
    let conditions = vec![Cond { t: 0.65, der: 1 }, Cond { t: 0., der: 0 }, Cond { t: 1., der: 0 },
        Cond { t: 0.65, der: 0 }, Cond { t: 0.3, der: 0 }, Cond { t: 0., der: 1 }];
    let averaged = Interpolant::lowest(conditions, 0., 1.).unwrap();
    row("averaged-knots", averaged.space().knots().iter().copied());
    row("averaged-fit", averaged.fit(&[raw(1.), raw(2.), raw(3.), raw(4.), raw(-2.), raw(0.4)])
        .unwrap().into_iter().flatten());
    let lone = Interpolant::lowest(vec![Cond { t: 0.6, der: 0 }], 0., 1.).unwrap();
    row("lone", lone.fit(&[raw(4.), [0.; 4]]).unwrap().into_iter().flatten());

    let u_breaks = [-1., -0.2, 1.3];
    let v_breaks = [0., 0.4, 0.7, 1.];
    let u = kernel::Interpolant::complete(kernel::Space::with_breaks(3, &u_breaks).unwrap(), &u_breaks).unwrap();
    let v = kernel::Interpolant::complete(kernel::Space::with_breaks(3, &v_breaks).unwrap(), &v_breaks).unwrap();
    let net = kernel::tensor_fit(&u, &v, |i, j| tensor_data(u.conds()[i], v.conds()[j])).unwrap();
    row("tensor-net", net.iter().flatten().copied().flatten());
    for (i, (s, t, a, b)) in [(-0.5, 0.1, 0, 0), (0.9, 0.4, 1, 2), (0., 1., 2, 1)].into_iter().enumerate() {
        row(&format!("tensor-{i}"), kernel::contract(&net, &u.space().basis(s, a).unwrap(), &v.space().basis(t, b).unwrap()));
    }
    let repeated = vec![Cond { t: 0.5, der: 0 }; 2];
    let outside = vec![Cond { t: -0.5, der: 0 }, Cond { t: 1., der: 0 }];
    row("fit-refusals", [
        Interpolant::lowest(repeated, 0., 1.).unwrap_err() == SplineFailure::Singular,
        Interpolant::lowest(outside, 0., 1.).unwrap_err() == SplineFailure::InvalidParameter,
        fit.fit(&[raw(0.); 3]).unwrap_err() == SplineFailure::InvalidCount,
        fit.fit(&[raw(f64::INFINITY); 4]).unwrap_err() == SplineFailure::NonFinite,
    ].map(f64::from));
}

fn tensor_data(u: Cond, v: Cond) -> [f64; 4] {
    let (s, t) = (u.t, v.t);
    let a = if u.der == 0 { s * s * s - 2. * s } else { 3. * s * s - 2. };
    let b = if v.der == 0 { 1. + t * t } else { 2. * t };
    [a * b, 2. * a * b, -a * b, if u.der + v.der == 0 { 1. } else { 0. }]
}

fn monotone() {
    use kernel::Monotone;
    let x = vec![0., 0.3, 0.7, 1.];
    let y = vec![0., 0.1, 0.85, 1.];
    let fair = Monotone::new(x.clone(), y.clone()).unwrap();
    let slowed = Monotone::with_end_factors(x.clone(), y.clone(), [0.25, 2.5]).unwrap();
    let tiny = Monotone::with_end_factors(x, y, [1e-22, 1e-25]).unwrap();
    let two = Monotone::with_end_factors(vec![0., 1.], vec![1., 4.], [3., 3.]).unwrap();
    for (key, fit) in [("ordinary", fair), ("speed", slowed), ("tiny", tiny), ("two", two)] {
        row(&format!("monotone-{key}"), [-1., 0., 0.1, 0.3, 0.5, 0.7, 0.9, 1., 2.].into_iter().flat_map(|t| fit.eval(t)));
    }
    row("monotone-refusals", [
        Monotone::new(vec![0., 0.], vec![0., 1.]).is_err(),
        Monotone::with_end_factors(vec![0., 1.], vec![0., 1.], [0., 1.]).is_err(),
        Monotone::with_end_factors(vec![0., 1.], vec![0., 1e308], [3., 1.]).is_err(),
    ].map(f64::from));
}
