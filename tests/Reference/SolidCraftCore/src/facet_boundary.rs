// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the pinned facet seam connectivity and boundary resolution checks.

use serde_json::{Value, json};
use solidcore::faceted_exchange::boundary::{coincident_vertices, resolvable_rings};

fn number(value: f64) -> Value {
    if value.is_nan() { json!("NaN") } else { json!(value) }
}

fn ring(key: &str, points: &[[f64; 3]], rings: &[&[u32]], precision: f64) {
    let resolvable = resolvable_rings(points, rings.iter().copied(), precision);
    let points = points.iter().map(|point| point.map(number)).collect::<Vec<_>>();
    let result = json!({"points": points, "rings": rings, "precision": number(precision), "resolvable": resolvable});
    println!("record\t{key}\t{result}");
}

fn weld(key: &str, points: &[[f64; 3]], tolerance: f64) {
    let representatives = coincident_vertices(points, tolerance);
    let result = json!({"points": points, "tolerance": tolerance, "representatives": representatives});
    println!("record\t{key}\t{result}");
}

fn main() {
    let origin = [0., 0., 0.];
    weld("empty-points", &[], 1.);
    weld("transitive", &[origin, [1.5, 0., 0.], [0.8, 0., 0.], [3., 0., 0.]], 1.);
    weld("inclusive", &[origin, [-0.5, 0., 0.], [0.50001, 0., 0.]], 0.5);
    weld("adjacent-cells-diagonal", &[[-0.02, -0.02, -0.02], [0.01, 0.01, 0.01], [0.07, 0.07, 0.07]], 0.1);
    weld("saturated-cells", &[[-1e20, 0., 0.], [1e20, 0., 0.], [1e20, 0.5, 0.], [-1e20, -0.5, 0.]], 1.);

    let touch = [origin, [4., 0., 0.], [0., 4., 0.], [0.5, 0.0005, 0.], [1., 0.5, 0.], [0.5, 1., 0.]];
    let both = [&[0, 1, 2][..], &[3, 4, 5][..]];
    ring("touching-rings", &touch, &both, 0.001);
    ring("separate-rings", &touch, &both, 0.0001);
    ring("unresolved-index", &touch, &[&[0, 4, 7]], 0.001);
    ring("empty-rings", &touch, &[], 0.001);
    ring("collapsed", &touch, &[&[0, 0, 1]], 0.001);
    ring("closing-duplicate", &touch, &[&[0, 1, 2, 0, 0]], 0.001);
    ring("nonincident-duplicate", &touch, &[&[0, 1, 0, 2]], 0.001);
    ring("zero-precision", &touch, &both, 0.);
    ring("nan-precision", &touch, &both, f64::NAN);
    let invalid = [origin, [4., 0., 0.], [f64::NAN, 4., 0.]];
    ring("nonfinite-corner", &invalid, &[&[0, 1, 2]], 0.001);
    let small = [origin, [2., 0., 0.], [0., 2., 0.], [0.5, 0.125, 0.], [1., 0.25, 0.], [0.5, 0.5, 0.]];
    ring("exact-precision", &small, &both, 0.125);
    let long = [origin, [10000., 0., 0.], [0., 10000., 0.], [8400., 0.001, 0.], [8401., 1., 0.], [8399., 1., 0.]];
    ring("near-long-edge", &long, &both, 0.01);
}
