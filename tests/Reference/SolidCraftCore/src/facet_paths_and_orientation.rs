// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes source path normalization, winding and sliver cleanup.

use serde_json::{Value, json};
use solidcore::faceted_exchange::decode_geometry::{ParametricLine, append_piece, heading, open_ring, union_bounds};
use solidcore::faceted_exchange::difference::{orient, remove_slivers};

fn line2(key: &str, origin: [f64; 2], direction: [f64; 2], distance: f64) {
    let parameters = [-1.5, 0., 0.3, 4.];
    let result = ParametricLine::planar(origin, direction, distance).map(|line| parameters.map(|u| line.at(u)));
    println!("record\t{key}\t{}", json!({"origin": origin, "direction": direction, "distance": distance, "parameters": parameters, "samples": result}));
}

fn line3(key: &str, origin: [f64; 3], direction: [f64; 3], distance: f64) {
    let parameters = [-2., 0., 0.8, 11.];
    let result = ParametricLine::spatial(origin, direction, distance).map(|line| parameters.map(|u| line.at(u)));
    println!("record\t{key}\t{}", json!({"origin": origin, "direction": direction, "distance": distance, "parameters": parameters, "samples": result}));
}

fn append<const N: usize>(key: &str, chain: Vec<[f64; N]>, piece: Vec<[f64; N]>) {
    let mut joined = chain.clone();
    append_piece(&mut joined, piece.clone());
    println!("record\t{key}\t{}",json!({"chain": points(&chain), "piece": points(&piece), "joined": points(&joined)}));
}

fn number(value: f64) -> Value {
    if value.is_nan() { json!("NaN") } else { json!(value) }
}

fn points<const N: usize>(p: &[[f64; N]]) -> Vec<Vec<Value>> {
    p.iter().map(|r| r.iter().copied().map(number).collect()).collect()
}

fn winding(key: &str, p: &[[f64; 3]], triangles: &[[u32; 3]]) {
    let mut result = triangles.to_vec();
    let accepted = orient(p, &mut result).is_ok();
    println!("record\t{key}\t{}", json!({"points": points(p), "triangles": triangles, "accepted": accepted, "result": accepted.then_some(result)}));
}

fn slivers(key: &str, p: &[[f64; 3]], triangles: &[[u32; 3]], minimum: f64) {
    let mut result = triangles.to_vec();
    let accepted = remove_slivers(p, &mut result, minimum).is_ok();
    println!("record\t{key}\t{}", json!({"points": points(p), "triangles": triangles, "minimum": number(minimum),
        "accepted": accepted, "result": accepted.then_some(result)}));
}

fn main() {
    line2("signed-planar-line", [30., -1.], [3., 4.], -7.);
    line2("large-planar-direction", [1., 2.], [1e250, 2e250], 2.5);
    line2("zero-planar-direction", [3., 4.], [0.; 2], 1.);
    line3("signed-spatial-line", [3., 5., 7.], [2., -4., 4.], -3.);
    line3("stationary-spatial-line", [3., 5., 7.], [2., -4., 4.], 0.);
    line3("tiny-spatial-direction", [3., 5., 7.], [0., 0., 0.5e-12], 1.);

    append("near-planar-seam", vec![[1., 5.], [0., 0.]], vec![[0.9e-6, 0.9e-6], [3., 4.]]);
    append("at-planar-seam-tolerance", vec![[1.,5.], [0.,0.]], vec![[1e-6, 0.], [3., 4.]]);
    append("near-spatial-seam", vec![[1., 5., 7.], [0., 0., 0.]], vec![[0.9e-6, 0.9e-6, -0.9e-6], [3., 4., 5.]]);
    append("empty-spatial-chain", vec![], vec![[3., 4., 5.]]);
    for (key, input) in [
        ("repeated-end-of-ring", vec![[0., 0.], [1., 0.], [1., 1.], [0., 0.9e-6]]),
        ("short-ring", vec![[0., 0.], [1., 0.], [0., 0.]]),
        ("at-ring-end-tolerance", vec![[0., 0.], [1., 0.], [1., 1.], [0., 1e-6]])
    ] {
        let normalized = open_ring(input.clone());
        println!("record\t{key}\t{}", json!({"input": input, "opened": normalized}));
    }
    let first = ([2., 4., -3.], [1., 2., 7.]);
    let second = ([1., -5., 0.], [8., 2., 1.]);
    let direction = [-2., 7.];
    println!("record\tunion-and-heading\t{}",json!({"first": first, "second": second, "union": union_bounds(first, second), "direction": direction, "heading": heading(direction)}));

    let p = [[0., 0., 0.], [2., 0., 0.], [0., 3., 0.], [0., 0., 4.], [2., 2., 0.]];
    let tetra = [[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]];
    winding("closed-outward", &p, &tetra);
    winding("closed-inward", &p, &tetra.map(|[a,b,c]| [a,c,b]));
    let mut mixed = tetra;
    mixed[0] = [0, 1, 2];
    winding("mixed-closed-winding", &p, &mixed);
    winding("open-sheet-winding", &p, &[[0, 1, 2], [1, 2, 4]]);
    winding("nonmanifold-three-uses", &p, &[[0, 1, 2], [1, 0, 3], [0, 1, 4]]);
    winding("bad-winding-index", &p, &[[0, 1, 7]]);
    winding("nonfinite-unused-winding-point", &[[f64::NAN, 0., 0.]], &[]);
    let translated = p.map(|[x,y,z]| [1e9 + x, -5e9 + y, 2e9 + z]);
    winding("translated-inward", &translated, &tetra.map(|[a,b,c]| [a,c,b]));
    slivers("doubled-area-strict", &p, &[[0, 1, 2], [0, 1, 3], [0, 0, 2]], 6.);
    slivers("sliver-negative-threshold", &p, &tetra, -1.);
    slivers("sliver-nan-threshold", &p, &tetra, f64::NAN);
    slivers("sliver-missing-index", &p, &[[0, 1, 20]], 0.);
}
