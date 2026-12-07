// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the pinned planar polygon recovery and shell grouping.

use serde_json::{Value, json};
use solidcore::faceted_exchange::faces::{Faces, flat_faces};
use solidcore_ops::faceted_exchange::component_shells;
use solidcore_record::facets::components;

fn number(value: f64) -> Value {
    if value.is_nan() { json!("NaN") } else { json!(value) }
}

fn faces(value: Faces) -> Value {
    let all_triangles = value.all_triangles();
    let polygons = value.polygons.into_iter().map(|p| json!({"outer": p.outer, "holes": p.holes})).collect::<Vec<_>>();
    json!({"points": value.points, "polygons": polygons, "allTriangles": all_triangles})
}

fn flat(key: &str, points: &[[f64; 3]], triangles: &[[u32; 3]], precision: f64) {
    let (recovered, refusal) = match flat_faces(points, triangles, precision) {
        Ok(value) => (faces(value), String::from("None")),
        Err(error) => (Value::Null, format!("{error:?}")),
    };
    let points = points.iter().map(|point| point.map(number)).collect::<Vec<_>>();
    let result = json!({"points": points, "triangles": triangles, "precision": number(precision), "recovered": recovered, "refusal": refusal});
    println!("record\t{key}\t{result}");
}

fn shells(key: &str, points: &[[f64; 3]], triangles: &[[u32; 3]], precision: f64) {
    let parts = components(triangles).into_iter().map(|part| {
        let (shells, refusal) = match component_shells(points, &part, precision) {
            Ok(shells) => (shells.into_iter().map(faces).collect::<Vec<_>>(), String::from("None")),
            Err(error) => (vec![], format!("{error:?}")),
        };
        json!({"closure": format!("{:?}", part.closure), "shells": shells, "refusal": refusal})
    }).collect::<Vec<_>>();
    let points = points.iter().map(|point| point.map(number)).collect::<Vec<_>>();
    let result = json!({"points": points, "triangles": triangles, "precision": number(precision), "parts": parts});
    println!("record\t{key}\t{result}");
}

fn main() {
    let precision = 0.001;
    let square = [[0., 0., 0.], [4., 0., 0.], [4., 4., 0.], [0., 4., 0.]];
    let two = [[0, 1, 2], [0, 2, 3]];
    flat("quad", &square, &two, precision);
    flat("reverse-quad", &square, &[[0, 2, 1], [0, 3, 2]], precision);
    flat("same-winding-edge", &square, &[[0, 1, 2], [2, 0, 3]], precision);
    flat("duplicate-owner", &square, &[[0, 1, 2], [0, 1, 2], [0, 2, 3]], precision);
    let shifted = square.map(|[x, y, z]| [1e10 + x, -1e10 + y, 30. + z]);
    flat("translated-quad", &shifted, &two, precision);
    let mut folded = square;
    folded[3][2] = 0.01;
    flat("folded-quad", &folded, &two, precision);
    folded[3][2] = 0.00005;
    flat("near-planar-quad", &folded, &two, precision);
    let near = [square[0], square[1], square[2], [0.00003, 0., 0.], [4., 4., 0.00002], square[3]];
    flat("near-weld", &near, &[[0, 1, 2], [3, 4, 5]], precision);
    let mut rim = square.to_vec();
    rim.push([4.01, -0.0002, 0.]);
    flat("thin-rim", &rim, &[[0, 1, 2], [0, 2, 3], [1, 0, 4]], precision);
    let mut annulus = square.to_vec();
    annulus.extend([[1., 1., 0.], [3., 1., 0.], [3., 3., 0.], [1., 3., 0.]]);
    flat("hole", &annulus,
        &[[0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]], precision);
    flat("collapsed-and-invalid", &square, &[[0, 0, 1], [0, 1, u32::MAX]], precision);
    flat("empty", &[], &[], precision);
    flat("zero-precision", &square, &two, 0.);
    flat("underflow-precision", &square, &two, f64::from_bits(1));
    let bad = [square[0], square[1], [f64::NAN, 0., 0.]];
    flat("nonfinite-position", &bad, &[[0, 1, 2]], precision);
    flat("ignored-nonfinite-position", &bad, &[[0, 2, 77]], precision);

    let points = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.],
        [5., 0., 0.], [6., 0., 0.], [5., 1., 0.], [5., -1., 0.], [5., 0., 1.]];
    shells("tetrahedron-and-fan", &points,
        &[[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3], [4, 5, 6], [5, 4, 7], [4, 5, 8]], precision);
    shells("open-component", &square, &two, precision);
    shells("shell-with-no-face", &square, &[[0, 0, 1]], precision);
    shells("shell-refusal", &bad, &[[0, 1, 2]], precision);
}
