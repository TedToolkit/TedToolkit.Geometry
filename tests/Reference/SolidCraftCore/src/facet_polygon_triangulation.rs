// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes tolerant source-face ear clipping and its spatial projection.

use serde_json::{Value, json};
use solidcore::faceted_exchange::triangulate::{triangulate, triangulate_face};

fn number(value: f64) -> Value {
    if value.is_nan() { json!("NaN") }
    else if value == f64::INFINITY { json!("Infinity") }
    else if value == f64::NEG_INFINITY { json!("-Infinity") }
    else { json!(value) }
}

fn points<const N: usize>(ring: &[[f64; N]]) -> Vec<Vec<Value>> {
    ring.iter().map(|p| p.iter().copied().map(number).collect()).collect()
}

fn observation<const N: usize>(key: &str, outer: &[[f64; N]], holes: &[Vec<[f64; N]>], result: (Vec<[f64; N]>, Vec<[u32; 3]>)) {
    let (vertices, triangles) = result;
    let holes = holes.iter().map(|h| points(h)).collect::<Vec<_>>();
    let result = json!({"outer": points(outer), "holes": holes, "points": points(&vertices), "triangles": triangles});
    println!("record\t{key}\t{result}");
}

fn planar(key: &str, outer: &[[f64; 2]], holes: &[Vec<[f64; 2]>]) {
    observation(key, outer, holes, triangulate(outer, holes));
}

fn spatial(key: &str, outer: &[[f64; 3]], holes: &[Vec<[f64; 3]>]) {
    observation(key, outer, holes, triangulate_face(outer, holes));
}

fn main() {
    let square = [[0., 0.], [10., 0.], [10., 10.], [0., 10.]];
    let mut clockwise = square;
    clockwise.reverse();
    planar("square", &square, &[]);
    planar("reverse-winding", &clockwise, &[]);
    planar("straight-run", &[[0., 0.], [5., 0.], [10., 0.], [10., 10.], [0., 10.]], &[]);
    planar("collinear", &[[0., 0.], [1., 0.], [2., 0.]], &[]);
    planar("crossed", &[[0., 0.], [4., 4.], [4., 0.], [0., 4.]], &[]);
    planar("self-touch", &[[0., 0.], [4., 0.], [3., 3.], [4., 6.], [0., 6.], [3., 3.]], &[]);
    planar("touching-hole", &square, &[vec![[0., 3.], [4., 3.], [4., 7.], [0., 7.]]]);
    planar("short-hole", &square, &[vec![[2., 2.], [3., 3.]]]);
    planar("empty", &[], &[]);
    planar("hole-without-outer", &[], &[vec![[0., 0.], [4., 0.], [4., 4.], [0., 4.]]]);
    let mut damaged = square.to_vec();
    damaged.splice(1..1, [[f64::NAN, 0.0], [f64::INFINITY, f64::NEG_INFINITY]]);
    planar("nonfinite-corners", &damaged, &[vec![[1., 1.], [2., 1.], [2., 2.]]]);

    let local = |x: f64, y: f64| [27_000. + x, -8_000. + y];
    let t = [local(0.,0.), local(100.,0.), local(200.,0.), local(300.,0.), local(300.,100.),
        local(200.,100.), local(200.,300.), local(100.,300.), local(100.,100.), local(0.,100.)];
    let holes = [vec![local(120.,20.), local(180.,20.), local(180.,80.), local(120.,80.)],
        vec![local(120.,120.), local(180.,120.), local(180.,280.), local(120.,280.)]];
    planar("translated-t-and-two-holes", &t, &holes);

    let on_plane = |[x, y]: [f64; 2]| [2. + x, -8. + y, x + y];
    let inclined = square.map(on_plane);
    let bore = vec![[3., 3.], [7., 3.], [7., 7.], [3., 7.]];
    spatial("inclined-face-with-hole", &inclined, &[bore.into_iter().map(on_plane).collect(), vec![[0.; 3]]]);
    let mut reversed = inclined;
    reversed.reverse();
    spatial("reversed-spatial-face", &reversed, &[]);
    let mut uneven = inclined;
    uneven[3][2] += 1e-5;
    spatial("nearly-planar-spatial-face", &uneven, &[]);
    spatial("undefined-normal-keeps-short-hole", &[[0., 0., 0.], [1., 1., 1.], [2., 2., 2.]], &[vec![[7., 0., 0.]]]);
}
