// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::query::path_plane::{PathPlanePiece, PieceFit, path_plane_normal};
use solidcore::Vec3;
use solidcore_ops::path_plane::plane_normal;

const TOL: f64 = 1e-6;
const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const Z: [f64; 3] = [0., 0., 1.];

fn unit(v: Vec3) -> Option<[f64; 3]> {
    let length = v.length();
    (length.is_finite() && length > 1e-9).then(|| (v * (1. / length)).to_array())
}

fn line(a: [f64; 3], b: [f64; 3]) -> PathPlanePiece {
    let directions: Vec<_> = unit(Vec3::from(b) - Vec3::from(a)).into_iter().flat_map(|u| [u; 2]).collect();
    PathPlanePiece { fit: PieceFit::Directions(directions.clone()), directions, arc_axis: None }
}

fn arc(axis: [f64; 3]) -> PathPlanePiece {
    PathPlanePiece { directions: vec![X, Y], arc_axis: Some(axis), fit: PieceFit::Axis(axis) }
}

fn span(height: f64) -> PathPlanePiece {
    let start = [10., 0., 0.];
    PathPlanePiece { directions: vec![Y], arc_axis: None,
        fit: PieceFit::ControlPoints { start, points: Some(vec![start, [12., 4., height], [10., 8., 0.]]) } }
}

fn emit(key: &str, pieces: &[PathPlanePiece], tolerance: f64) {
    let result = path_plane_normal(pieces, tolerance);
    assert_eq!(result, plane_normal(pieces, tolerance));
    if let Some([x, y, z]) = result {
        println!("{key}\t{x:.17e}\t{y:.17e}\t{z:.17e}");
    } else {
        println!("{key}");
    }
}

fn main() {
    let a = [0., 0., 0.];
    let b = [10., 0., 0.];
    let c = [10., 8., 0.];
    emit("line-turn", &[line(a, b), line(b, c)], TOL);
    emit("twisted-lines", &[line(a, b), line(b, c), line(c, [10., 8., 6.])], TOL);
    emit("straight", &[line(a, [0., 0., 10.])], TOL);
    emit("first-arc", &[arc([0., 0., -3.])], TOL);
    emit("arc-overrides-turn", &[line(a, b), line(b, c), arc([0., 0., -3.]), arc(Z)], TOL);
    emit("perpendicular-axes", &[arc(Z), arc(Y)], TOL);
    emit("flat-span", &[line(a, b), span(0.)], TOL);
    emit("bulging-span", &[line(a, b), span(3.)], TOL);
    emit("angular-inside", &[arc(Z), line(a, [1., 0., 0.5e-6])], TOL);
    emit("angular-outside", &[arc(Z), line(a, [1., 0., 2e-6])], TOL);
    emit("empty", &[], TOL);
    emit("tiny-line", &[line(a, [1e-9, 0., 0.])], TOL);
    emit("zero-line", &[line(a, a)], TOL);
    let unprojected = PathPlanePiece { directions: vec![X], arc_axis: None,
        fit: PieceFit::ControlPoints { start: a, points: None } };
    emit("unprojected", &[unprojected], TOL);
    let nan = PathPlanePiece { directions: vec![[f64::NAN; 3]], arc_axis: Some([f64::NAN; 3]),
        fit: PieceFit::Axis([f64::NAN; 3]) };
    emit("nan", &[nan], TOL);
}
