// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::paper_gaps as gaps;
use solidcore_record::{Plane, Vec3};

type Point = [f64; 2];
type Segment = (Point, Point);
const A: Point = [0., 0.];
const B: Point = [10., 0.];

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn cut(key: &str, (a, b): Segment, lines: &[Segment], boxes: &[[Point; 4]], margin: f64) {
    let pieces = gaps::cut(a, b, lines, boxes, margin).expect("valid obstacles");
    emit(key, [pieces.len() as f64].into_iter().chain(pieces.into_iter()
        .flat_map(|p| [p.start[0], p.start[1], p.end[0], p.end[1], p.distance])));
}

fn main() {
    let line = |x| ([x, -2.], [x, 2.]);
    let rect = [[7., -1.], [8., -1.], [8., 1.], [7., 1.]];
    let mut reversed = rect;
    reversed.reverse();
    cut("merged", (A, B), &[line(4.), line(5.)], &[rect], 0.5);
    cut("reversed", (B, A), &[line(5.), line(4.)], &[reversed], 0.5);
    cut("overlap", (A, B), &[([4., 0.], [2., 0.]), ([6., 0.], [9., 0.])], &[], 1.);
    cut("covered", (A, B), &[(A, B)], &[], 0.5);
    cut("unobstructed", (A, B), &[([4., 1.], [6., 1.])], &[[[3., 1.], [5., 1.], [5., 3.], [3., 3.]]], 0.5);
    cut("zero-margin-crossing", (A, B), &[line(4.)], &[], 0.);
    for (key, scale) in [("small", 1e-5), ("unit", 1.), ("large", 1e4)] {
        let b = [scale, 0.];
        let x = 0.5 * scale;
        let crossing = ([x, -x], [x, x]);
        let rect = [[0.4 * scale, -0.1 * scale], [0.6 * scale, -0.1 * scale],
            [0.6 * scale, 0.1 * scale], [0.4 * scale, 0.1 * scale]];
        cut(key, (A, b), &[crossing], &[rect], 0.1 * scale);
    }

    let cross = gaps::centre_cross([10., 20.], 3., 2.).unwrap();
    emit("center-cross", cross.into_iter().flatten().flatten().chain([
        gaps::straight_length(cross[0][0], cross[0][1]),
        flag(gaps::centre_cross([1e5, 0.], 3., 2.).is_none()),
    ]));
    let (a, b) = gaps::extend([1., 1.], [4., 5.], 2.5).unwrap();
    let (long_a, long_b) = gaps::extend(A, [2e5, 0.], 0.).unwrap();
    emit("extension", a.into_iter().chain(b).chain(long_a).chain(long_b));
    let plane = Plane { origin: Vec3::new(10., 0., 0.), ..Plane::XY };
    let height_only = [Vec3::new(11., 2., 3.), Vec3::new(11., 2., 9.)];
    let diagonal = [height_only[0], Vec3::new(12., 2., 9.)];
    emit("projection", [flag(gaps::projected_endpoints_are_distinct(plane, height_only)),
        flag(gaps::projected_endpoints_are_distinct(plane, diagonal))]);
    let crossed = [[0., 0.], [1., 1.], [0., 1.], [1., 0.]];
    emit("refusals", [
        flag(gaps::cut(A, B, &[], &[crossed], 0.5).is_err()),
        flag(gaps::cut([f64::MAX, 0.], B, &[], &[], 0.5).is_err()),
        flag(gaps::cut(A, B, &[], &[], f64::NAN).is_err()),
        flag(gaps::cut(A, B, &[], &[], 5001.).is_err()),
        flag(gaps::cut(A, B, &[(A, A)], &[], 0.5).is_err()),
        flag(gaps::cut(A, B, &vec![([2., 0.], [2., 1.]); 100_001], &[], 0.5).is_err()),
        flag(gaps::extend(B, B, 1.).is_err()),
        flag(gaps::extend(A, B, f64::NAN).is_err()),
        flag(gaps::extend(A, B, 5001.).is_err()),
        flag(gaps::extend([0., f64::INFINITY], B, 1.).is_err()),
        flag(gaps::extend([-f64::MAX, 0.], [f64::MAX, 0.], 0.).is_err()),
    ]);
}
