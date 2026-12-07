// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::{mesh_edit as mesh, stroke_runs};
use solidcore_record::Vec3;
use std::f64::consts::TAU;

const PLACEMENT: [[f64; 4]; 4] = [
    [-2., 0.25, 0., 0.], [0.5, 3., 0.125, 0.], [0., 0.75, 1.5, 0.], [4., -1., 7., 1.],
];
const TINY: [[f64; 4]; 4] = [
    [1e-8, 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.],
];
const COS_30: f64 = 0.866;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn xyz(v: Vec3) -> [f64; 3] { [v.x, v.y, v.z] }
fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn mesh_cases() {
    let point = Vec3::new(2., 4., 6.);
    let shape = Vec3::new(8., 2., 4.);
    let reference = Vec3::new(4., 2., 2.);
    let placed = mesh::placed_point(&PLACEMENT, point, 0.01).unwrap();
    row("mesh-placement", xyz(mesh::deform(point, shape, reference, 0.5).unwrap()).into_iter()
        .chain(xyz(mesh::deform(point, shape, reference, -0.75).unwrap()))
        .chain(xyz(placed)).chain([
            flag(mesh::reverses_winding(&PLACEMENT, 1e-6).unwrap()),
            flag(mesh::reverses_winding(&TINY, 1e-8).unwrap()),
        ]));
    row("mesh-plane-points", mesh::snap_to_plane([-0.001, 2., 3.], 0, 0.001).into_iter()
        .chain(mesh::snap_to_plane([0.001, 2., 3.], 0, 0.001))
        .chain(mesh::snap_to_plane([0.002, 2., 3.], 0, 0.001))
        .chain(mesh::crossing([-1., 2., 3.], [3., 6., 3.], 0).unwrap())
        .chain(mesh::crossing([3., 6., 1.], [1., 2., -3.], 2).unwrap()));
    let a = mesh::mirror([2., -0.0009, 4.], 1, 0.001);
    let b = mesh::mirror([2., -0.001, 4.], 1, 0.001);
    let c = mesh::mirror([2., -1., 4.], 3, 0.001);
    row("mesh-mirror", a.0.into_iter().chain([flag(a.1)]).chain(b.0).chain([flag(b.1)])
        .chain(c.0).chain([flag(c.1)]));
    row("mesh-affine-thresholds", (0..3).flat_map(|axis| [
        mesh::mirror_seam_limit(&PLACEMENT, axis, 0.005).unwrap(),
        mesh::plane_snap_limit(&PLACEMENT, axis, 0.005).unwrap(),
    ]));
    let zero_column = [[0., 2., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]];
    let zero_row = [[0., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]];
    row("mesh-refusals", [
        flag(mesh::reverses_winding(&TINY, 1e-7).is_none()),
        flag(mesh::reverses_winding(&PLACEMENT, f64::NAN).is_none()),
        flag(mesh::reverses_winding(&zero_row, 1e-7).is_none()),
        flag(mesh::deform(point, shape, reference, f64::NAN).is_none()),
        flag(mesh::placed_point(&PLACEMENT, point, f64::MAX).is_none()),
        flag(mesh::crossing([0., 1., 0.], [0., 2., 0.], 0).is_none()),
        flag(mesh::crossing([0., 1., 0.], [0., 2., 0.], 3).is_none()),
        flag(mesh::plane_snap_limit(&PLACEMENT, 0, f64::NAN).is_none()),
        flag(mesh::plane_snap_limit(&PLACEMENT, 0, -1.).is_none()),
        flag(mesh::plane_snap_limit(&PLACEMENT, 3, 0.).is_none()),
        flag(mesh::plane_snap_limit(&zero_column, 0, 0.005).is_none()),
        flag(mesh::mirror_seam_limit(&zero_row, 0, 0.005).is_none()),
    ]);
}

fn runs_row(key: &str, points: &[[f64; 2]], closed: bool, step: f64, cosine: f64) {
    let runs = stroke_runs::runs(points, closed, step, cosine);
    row(key, [runs.len() as f64].into_iter().chain(runs.into_iter().flat_map(|run|
        [flag(run.closed), run.points.len() as f64].into_iter().chain(run.points.into_iter().flatten()))));
}

fn polyline_cases() {
    let bend = 10_f64.to_radians();
    let line = [[0., 0.], [10., 0.], [10., 10.], [10. + 10. * bend.sin(), 10. + 10. * bend.cos()]];
    runs_row("polyline-open", &line, false, 0.001, COS_30);
    let mut ring: Vec<_> = (0..48).map(|index| {
        let angle = TAU * f64::from(index) / 48.;
        [50. + 5. * angle.cos(), 50. + 5. * angle.sin()]
    }).collect();
    ring.push(ring[0]);
    runs_row("polyline-smooth-loop", &ring, true, 0.001, COS_30);
    runs_row("polyline-open-ring", &ring, false, 0.001, COS_30);
    runs_row("polyline-square", &[[0., 0.], [10., 0.], [10., 10.], [0., 10.]], true, 0.001, COS_30);
    let mut drop_: Vec<_> = (0..=40).map(|i| {
        let angle = (30. + 7.5 * f64::from(i)).to_radians();
        [5. * angle.cos(), 5. * angle.sin()]
    }).collect();
    drop_.push([5. / 30_f64.to_radians().cos(), 0.]);
    runs_row("polyline-single-corner", &drop_, true, 0.001, COS_30);
    runs_row("polyline-step", &[[0., 0.], [0., 0.0004], [10., 0.], [10., 0.], [20., 0.]], false, 0.001, COS_30);
    runs_row("polyline-angle-boundary", &[[0., 0.], [2., 0.], [2., 1.]], false, 1., 0.);
    runs_row("polyline-collapse", &[[3., 4.], [3., 4.]], true, 0.001, COS_30);
    runs_row("polyline-empty", &[], true, 0.001, COS_30);
    let invalid = [[0., 0.], [10., 0.], [f64::NAN, 0.], [30., 0.], [40., 0.]];
    for (key, closed) in [("polyline-nan-open", false), ("polyline-nan-loop", true)] {
        let runs = stroke_runs::runs(&invalid, closed, 0.001, COS_30);
        row(key, [runs.len() as f64].into_iter().chain(runs.into_iter().flat_map(|run| [
            flag(run.closed), run.points.len() as f64,
            run.points.iter().filter(|p| p[0].is_nan()).count() as f64,
        ])));
    }
}

fn main() {
    mesh_cases();
    polyline_cases();
}
