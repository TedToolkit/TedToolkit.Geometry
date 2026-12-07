// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::{form_cage, form_subdivision as sub};
use solidcore_record::Vec3;
use std::collections::BTreeMap;

const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn xyz(v: Vec3) -> [f64; 3] { [v.x, v.y, v.z] }
fn flag(v: bool) -> f64 { if v { 1. } else { 0. } }

fn incidence(faces: &[Vec<usize>], n: usize) -> (Vec<sub::StepEdge>, Vec<Vec<usize>>) {
    let mut lookup = BTreeMap::new();
    let mut edges = Vec::<sub::StepEdge>::new();
    for (face, vertices) in faces.iter().enumerate() {
        for (&a, &b) in vertices.iter().zip(vertices.iter().cycle().skip(1)) {
            let key = [a.min(b), a.max(b)];
            let len = edges.len();
            let id = *lookup.entry(key).or_insert(len);
            if id == len {
                edges.push(sub::StepEdge { vertices: key, faces: [Some(face), None], sharpness: 0. });
            } else {
                edges[id].faces[1] = Some(face);
            }
        }
    }
    let mut incident = vec![Vec::new(); n];
    for (i, edge) in edges.iter().enumerate() {
        for &v in &edge.vertices { incident[v].push(i); }
    }
    (edges, incident)
}

fn main() {
    let quad = [O, X * 2., (X + Y) * 2., Y * 2.];
    let quad_faces = [vec![0, 1, 2, 3]];
    let (edges, incident) = incidence(&quad_faces, quad.len());
    let corners = [0.5, 0., 0., 10.];
    let q = sub::step_points(&quad, &quad_faces, &edges, &incident, &corners).expect("fractional boundary step");
    row("quad-step", q.iter().copied().flat_map(xyz));
    let q_limits = [
        sub::crease_limit(q[0], [q[4], q[7]]), sub::crease_limit(quad[1], [quad[0], quad[2]]),
        sub::crease_limit(quad[2], [quad[1], quad[3]]), quad[3],
    ];
    row("quad-limits", q_limits.into_iter().flat_map(xyz));
    let triangle = [vec![0, 1, 2]];
    let (tri_edges, tri_incident) = incidence(&triangle, 3);
    row("triangle-step", sub::step_points(&quad[..3], &triangle, &tri_edges, &tri_incident, &[0.; 3])
        .expect("polygonal source").into_iter().flat_map(xyz));

    let cube = form_cage::build(form_cage::Primitive::Box, [2.; 3], [1; 3], [0.; 2], &[]).expect("cube");
    let (mut edges, mut incident) = incidence(&cube.faces, cube.points.len());
    let smooth = sub::step_points(&cube.points, &cube.faces, &edges, &incident, &[0.; 8]).expect("closed step");
    row("cube-step", smooth.into_iter().flat_map(xyz));
    for row in &mut incident { row.reverse(); }
    edges[0].sharpness = 0.25;
    edges[3].sharpness = 0.75;
    let rounded = sub::step_points(&cube.points, &cube.faces, &edges, &incident, &[0.; 8]).expect("fractional pair");
    row("cube-creases", rounded.into_iter().flat_map(xyz));
    let mut altered = incident.clone();
    altered[0][0] = altered[0][1];
    let mut wrong_owners = edges.clone();
    wrong_owners[0].faces.swap(0, 1);
    let mut winding = cube.faces.clone();
    winding[0].reverse();
    let mut duplicate = edges.clone();
    duplicate[1] = duplicate[0];
    row("incidence-refusals", [
        flag(sub::step_points(&cube.points, &cube.faces, &edges, &altered, &[0.; 8]).is_err()),
        flag(sub::step_points(&cube.points, &cube.faces, &wrong_owners, &incident, &[0.; 8]).is_err()),
        flag(sub::step_points(&cube.points, &winding, &edges, &incident, &[0.; 8]).is_err()),
        flag(sub::step_points(&cube.points, &cube.faces, &duplicate, &incident, &[0.; 8]).is_err()),
    ]);

    let center = cube.points[0];
    let neighbors: Vec<_> = incident[0].iter().map(|&i| {
        let [a, b] = edges[i].vertices;
        cube.points[if a == 0 { b } else { a }]
    }).collect();
    let diagonals: Vec<_> = cube.faces.iter().filter_map(|v| v.iter().position(|&i| i == 0).map(|p| cube.points[v[(p + 2) % 4]])).collect();
    row("vertex-masks", xyz(sub::smooth_limit(center, neighbors, diagonals, 3)).into_iter()
        .chain(xyz(sub::crease_limit(quad[0], [quad[1], quad[3]])))
        .chain([0.5, 1.75, 10.].map(sub::decay_sharpness)));

    let net = std::array::from_fn(|i| {
        let u = (i % 4) as f64;
        let v = (i / 4) as f64;
        Vec3::new(u, 2. * v, u * u - v * v + u * v)
    });
    row("bezier-patch", sub::regular_bezier(net).into_iter().flat_map(xyz));
    row("normals", sub::vertex_normals(&[O, X, Y, Z], &[[0, 1, 2], [0, 2, 3]]).expect("area normals").into_iter().flat_map(xyz));
    row("tiny-normals", sub::vertex_normals(&[O, Y * 1e-6, Z * 1e-6], &[[0, 1, 2]])
        .expect("normal floor").into_iter().flat_map(xyz));
    row("auxiliary", xyz(sub::centroid([X * 1e16, X, -X * 1e16].into_iter()).expect("ordered centroid"))
        .into_iter().chain(xyz(sub::mirror_tangent(Vec3::new(6., 2., -5.), 0).expect("mirror tangent")))
        .chain([flag(sub::converged_limit(X, X + Y * 1e-13)), flag(sub::converged_limit(X, X + Y * 1e-11)),
                flag(sub::extrusion_delta(Z)), flag(sub::extrusion_delta(O)), flag(sub::mirror_tangent(X, 0).is_none())]));
    let wall = sub::trim_wall(&[O, X, X + Y], [O, X + Y], Z * 2.).expect("bent ruled wall");
    row("trim-wall", wall.top.into_iter().chain(wall.normals).chain(wall.controls).flat_map(xyz));
    row("wall-refusals", [
        flag(sub::trim_wall(&[O, X], [O, X], X).is_err()),
        flag(sub::trim_wall(&[O, Vec3::new(100_000., 0., 0.)], [O, X], X).is_err()),
        flag(sub::move_trim_wall(Z, -Z).is_err()),
        flag(sub::trim_wall(&[O, X * 1e-10], [O, X], Z).is_err()),
    ]);
}
