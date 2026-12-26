// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::geom::datum::{self as kernel, Tolerances};
use solidcore::Kernel;
use solidcore_ops::{datum as ops, Error};
use solidcore_record::brep::{Brep, Curve, Edge, Frame};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};

const O: [f64; 3] = [0.; 3];
const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const UNIT: [f64; 2] = [0., 1.];

fn emit(key: &str, data: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in data {
        print!("\t{value:.17e}");
    }
    println!();
}

fn refusal(key: &str, reason: ops::DatumRefusal) {
    use ops::DatumRefusal::*;
    match reason {
        NotStraight { edge } => emit(key, [-1.].into_iter().chain(edge.map(|i| i as f64))),
        NotCircular { edge } => emit(key, [-2.].into_iter().chain(edge.map(|i| i as f64))),
        NoDirection => emit(key, [-3.]),
        PastEnd { fraction } => emit(key, [-4., fraction]),
        ChainNotConnected { after } => emit(key, [-5., after as f64]),
        ArcLengthNotSolved => emit(key, [-6.]),
        LengthBelowFloor { asked, floor } => emit(key, [-7., asked, floor]),
        _ => panic!("unexpected refusal on {key}: {reason:?}"),
    }
}

fn report<T>(key: &str, result: solidcore_ops::Result<T>, read: impl FnOnce(T) -> Vec<f64>) {
    match result {
        Ok(value) => emit(key, [1.].into_iter().chain(read(value))),
        Err(Error::Datum(reason)) => refusal(key, reason),
        Err(Error::Argument | Error::Refused { .. }) => emit(key, [-8.]),
        Err(error) => panic!("unexpected error on {key}: {error}"),
    }
}

fn frame(origin: [f64; 3]) -> Frame {
    Frame { origin, x_axis: X, y_axis: Y }
}

fn cubic(points: [[f64; 3]; 4], start: f64) -> Curve {
    Curve::Spline { points: points.into(), knots: [[start; 4], [start + 1.; 4]].concat() }
}

fn quarter_conic(x: f64, y: f64) -> Curve {
    Curve::RationalSpline { knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![[x, 0., 0., 1.], [x * FRAC_1_SQRT_2, y * FRAC_1_SQRT_2, 0., FRAC_1_SQRT_2], [0., y, 0., 1.]] }
}

fn circle(origin: [f64; 3], radius: f64) -> Curve {
    Curve::Circle { frame: frame(origin), radius }
}

fn line(start: [f64; 3], end: [f64; 3]) -> Curve {
    Curve::Line { start, end }
}

fn read_line(value: ops::Line) -> Vec<f64> {
    value.origin.into_iter().chain(value.direction).collect()
}

fn read_circle(value: ops::Circle) -> Vec<f64> {
    value.centre.into_iter().chain(value.axis).chain([value.radius]).collect()
}

fn read_along(value: ops::Along) -> Vec<f64> {
    value.point.into_iter().chain(value.tangent).chain([value.bound]).collect()
}

fn edge(curve: Curve, nurbs: Option<Curve>, interval: [f64; 2]) -> Edge {
    Edge { curve, nurbs, interval, vertices: [0, 1], tolerance: 0., uses: vec![] }
}

fn main() {
    let flat = |offset| cubic([O, [1., offset, 0.], [3., 0., 0.], [4., 0., 0.]], 0.);
    let rational_line = |weight| Curve::RationalSpline { knots: vec![0., 0., 0., 0., 1., 1., 1., 1.],
        homogeneous: vec![[0., 0., 0., 1.], [weight, 0., 0., weight], [6., 0., 0., 2.], [4., 0., 0., 1.]] };
    let segment = line([0., 30., 20.], [40., 30., 20.]);
    let circle_label = circle([60., 0., 10.], 5.);
    let polyline = Curve::Polyline { points: vec![O, [1., 0., 0.], [4., 0., 0.]] };
    let ellipse = Curve::Ellipse { frame: frame(O), radii: [10., 4.] };
    let mut body = Brep { version: 1, tolerance: 1e-5, regions: vec![], shells: vec![],
        faces: vec![], edges: vec![], vertices: vec![] };
    for (key, curve) in [("line-label", segment.clone()), ("line-degenerate", line([5.; 3], [5.; 3])),
        ("line-circle", circle_label.clone()), ("line-spline", flat(0.)), ("line-hair", flat(1e-7)),
        ("line-off", flat(1e-3)), ("line-rational", rational_line(2.)), ("line-zero-weight", rational_line(0.)),
        ("line-polyline", polyline.clone())] {
        body.edges.push(edge(curve, None, UNIT));
        report(key, ops::edge_line(&body, body.edges.len() - 1), read_line);
    }
    for (key, curve) in [("circle-label", circle_label.clone()), ("circle-ellipse-spline", quarter_conic(10., 4.)),
        ("circle-straight-spline", flat(0.)), ("circle-equal-ellipse-label", Curve::Ellipse { frame: frame(O), radii: [10.; 2] }),
        ("circle-zero-radius", circle(O, 0.))] {
        report(key, ops::curve_circle(&curve), read_circle);
    }
    let symmetric = [[0., 0., 0.], [10., 10., 0.], [30., 10., 0.], [40., 0., 0.]];
    let asym = cubic([O, [10., 25., 0.], [30., -5., 0.], [40., 10., 0.]], 0.);
    let regular = cubic(symmetric, 0.);
    let circle_spline = quarter_conic(10., 10.);
    let coarse = cubic([O, [10., 1., 0.], [30., 9., 0.], [40., 16., 0.]], 1e9);
    for (key, curve, range, f) in [
        ("along-line", segment.clone(), [0.25, 0.75], 0.25), ("along-circle", circle_label.clone(), [0., FRAC_PI_2], 1. / 3.),
        ("along-spline", regular.clone(), UNIT, 0.5), ("along-asymmetric", asym.clone(), UNIT, 0.25),
        ("along-rational", circle_spline.clone(), UNIT, 1. / 3.), ("along-ellipse", ellipse.clone(), [0., FRAC_PI_2], 0.5),
        ("along-ellipse-across-zero", ellipse.clone(), [-0.1, FRAC_PI_2], 0.5),
        ("along-polyline", polyline, [0., 2.], 0.75), ("along-start", circle_spline.clone(), UNIT, 0.),
        ("along-end", regular.clone(), UNIT, 1.), ("along-rational-end", circle_spline, UNIT, 1.),
        ("along-before", segment.clone(), UNIT, -0.1), ("along-after", segment.clone(), UNIT, 1.1),
        ("along-nan", segment.clone(), UNIT, f64::NAN), ("along-infinity", segment.clone(), UNIT, f64::INFINITY),
        ("along-reversed", segment, [1., 0.], 0.5), ("along-coarse", coarse, [1e9, 1e9 + 1.], 0.5),
        ("along-long-10", cubic(symmetric.map(|p| p.map(|v| v * 10.)), 0.), UNIT, 0.5),
        ("along-long-100", cubic(symmetric.map(|p| p.map(|v| v * 100.)), 0.), UNIT, 0.5),
    ] {
        report(key, ops::point_along_curve(&curve, range, f), read_along);
    }
    let first = line(O, [10., 0., 0.]);
    let arc = circle([10., 10., 0.], 10.);
    let chain = [(first.clone(), UNIT), (arc, [-FRAC_PI_2, 0.])];
    for (key, f) in [("chain-start", 0.), ("chain-line", 5. / (10. + 5. * PI)),
        ("chain-arc", (10. + 2.5 * PI) / (10. + 5. * PI)), ("chain-end", 1.)] {
        report(key, ops::point_along_curves(&chain, f), read_along);
    }
    report("chain-corner", ops::point_along_curves(&[(first.clone(), UNIT),
        (line([10., 0., 0.], [10., 10., 0.]), UNIT)], 0.5), read_along);
    report("chain-gap", ops::point_along_curves(&[(first, UNIT),
        (line([10.01, 0., 0.], [20., 0., 0.]), UNIT)], 0.75), read_along);
    report("chain-short", ops::point_along_curves(&[(line(O, [2e-6, 0., 0.]), UNIT),
        (line([2e-6, 0., 0.], [4e-6, 0., 0.]), UNIT)], 0.5), read_along);
    report("chain-asymmetric", ops::point_along_curves(&[(line([-15., 0., 0.], O), UNIT),
        (asym, UNIT)], 0.75), read_along);
    report("chain-empty", ops::point_along_curves(&[], 0.5), read_along);
    let kernel = Kernel::default();
    let tolerance = Tolerances { linear: 1e-10, ..Tolerances::of_model(&kernel) };
    let line = solidcore_convert::curve(&line([-40., 0., 0.], O)).unwrap();
    let spline = solidcore_convert::curve(&regular).unwrap();
    let error = kernel::curve::point_at_fraction_of_chain(&kernel, &[(&line, UNIT), (&spline, UNIT)], 0.75, &tolerance)
        .expect_err("a tolerance below the Rust bracket floor");
    match error.datum_failure() {
        Some(kernel::DatumFailure::LengthBelowFloor { asked, floor }) => emit("chain-floor", [-7., *asked, *floor]),
        _ => panic!("unexpected chain floor refusal: {error:?}"),
    }
    body.edges = vec![edge(circle(O, 10.), Some(quarter_conic(10., 10.)), UNIT),
        edge(circle(O, 10.), None, [0., TAU]), edge(ellipse, Some(quarter_conic(10., 4.)), UNIT)];
    report("edge-labeled-circle", ops::edge_circle(&body, 0), read_circle);
    report("edge-labeled-ellipse-circle", ops::edge_circle(&body, 2), read_circle);
    report("edge-invalid", ops::edge_circle(&body, 9), read_circle);
    report("edge-arc", ops::point_along_edge(&body, 0, 1. / 3.), read_along);
    report("edge-full", ops::point_along_edge(&body, 1, 0.75), read_along);
    report("edge-ellipse", ops::point_along_edge(&body, 2, 0.5), read_along);
}
