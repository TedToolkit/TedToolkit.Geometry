// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::form_cage::{self as cage, CageExtrusion, CageGeometry, ExtrusionSelection, Primitive, Projection};
use solidcore_record::Vec3;

const DIMS: [f64; 3] = [8., 10., 12.];
const O: Vec3 = Vec3::new(0., 0., 0.);
const X: Vec3 = Vec3::new(1., 0., 0.);
const Y: Vec3 = Vec3::new(0., 1., 0.);
const Z: Vec3 = Vec3::new(0., 0., 1.);

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn xyz(v: Vec3) -> [f64; 3] { [v.x, v.y, v.z] }
fn flag(v: bool) -> f64 { if v { 1. } else { 0. } }

fn geometry_values(cage: CageGeometry) -> impl Iterator<Item = f64> {
    [cage.points.len() as f64, cage.faces.len() as f64].into_iter()
        .chain(cage.points.into_iter().flat_map(xyz))
        .chain(cage.faces.into_iter().flatten().map(|index| index as f64))
}

fn record_extrusion(key: &str, result: CageExtrusion) {
    row(key, geometry_values(result.cage)
        .chain([result.cap.len() as f64, result.walls.len() as f64])
        .chain(result.cap.into_iter().flat_map(|(source, target)| [source as f64, target as f64]))
        .chain(result.walls.into_iter().flat_map(|wall| [wall.face, wall.base[0], wall.base[1], wall.cap[0], wall.cap[1]]
            .map(|index| index as f64))));
}

fn main() {
    for (key, kind, segments) in [
        ("box", Primitive::Box, [2, 1, 2]), ("plane", Primitive::Plane, [2, 3, 1]),
        ("quadball", Primitive::Quadball, [2, 1, 1]), ("cylinder", Primitive::Cylinder, [1, 2, 1]),
        ("sphere", Primitive::Sphere, [1, 2, 1]), ("torus", Primitive::Torus, [2, 1, 1]),
        ("tube", Primitive::Tube, [2, 2, 1]), ("pipe-default", Primitive::Pipe, [1, 2, 1]),
    ] {
        row(key, geometry_values(cage::build(kind, DIMS, segments, [5., 2.], &[]).expect("bounded primitive")));
    }
    row("radial-box", geometry_values(cage::radial_box(8., 3).expect("radial cube")));
    let bent = [O, Vec3::new(0., 0., 10.), Vec3::new(0., 10., 10.), Vec3::new(0., 10., 0.)];
    row("pipe-bent", geometry_values(cage::build(Primitive::Pipe, [0.4, 0.4, 30.], [1, 3, 1], [0.; 2], &bent)
        .expect("nonplanar transport limit")));
    let many: Vec<_> = (0..17).map(|i| Vec3::new(0., 0., f64::from(i))).collect();
    let allowed = cage::build(Primitive::Pipe, DIMS, [16, 13, 1], [0.; 2], &many).expect("within face budget");
    row("primitive-refusals", [
        flag(cage::build(Primitive::Plane, [f64::NAN, 10., 10.], [1; 3], [0.; 2], &[]).is_err()),
        flag(cage::build(Primitive::Box, DIMS, [0, 1, 1], [0.; 2], &[]).is_err()),
        flag(cage::build(Primitive::Torus, DIMS, [1; 3], [2., 2.], &[]).is_err()),
        flag(cage::build(Primitive::Tube, DIMS, [1; 3], [2., 0.], &[]).is_err()),
        flag(cage::build(Primitive::Pipe, DIMS, [1; 3], [0.; 2], &[O, X, O]).is_err()),
        flag(cage::build(Primitive::Pipe, DIMS, [1; 3], [0.; 2], &[O, O]).is_err()),
        flag(cage::build(Primitive::Pipe, DIMS, [16, 16, 1], [0.; 2], &many).is_err()),
        flag(cage::validate(DIMS, [1; 3], [0.; 2], &[Vec3::new(100_001., 0., 0.)]).is_err()),
        flag(cage::radial_box(8., 5).is_err()),
        allowed.faces.len() as f64,
    ]);

    let grid = cage::build(Primitive::Plane, DIMS, [2, 2, 1], [0.; 2], &[]).expect("editable grid");
    let displacement = Vec3::new(0., 0., 2.);
    record_extrusion("face-extrusion", cage::extrude(&grid.points, &grid.faces, ExtrusionSelection::Faces(&[3, 1, 0, 2]),
        displacement, false).expect("whole cap"));
    record_extrusion("boundary-extrusion", cage::extrude(&grid.points, &grid.faces, ExtrusionSelection::Boundary(&[[1, 0], [4, 1]]),
        displacement, false).expect("free edges"));
    record_extrusion("zero-replay", cage::extrude(&grid.points, &grid.faces, ExtrusionSelection::Faces(&[0]),
        O, true).expect("influence replay"));
    row("extrusion-refusals", [
        flag(cage::extrude(&grid.points, &grid.faces, ExtrusionSelection::Faces(&[0]), O, false).is_err()),
        flag(cage::extrude(&grid.points, &grid.faces, ExtrusionSelection::Faces(&[0, 0]), displacement, false).is_err()),
        flag(cage::extrude(&grid.points, &grid.faces, ExtrusionSelection::Faces(&[0, 3]), displacement, false).is_err()),
        flag(cage::extrude(&grid.points, &grid.faces, ExtrusionSelection::Boundary(&[[1, 2]]), displacement, false).is_err()),
        flag(cage::extrude(&grid.points, &grid.faces, ExtrusionSelection::Boundary(&[[0, 1], [1, 0]]), displacement, false).is_err()),
        flag(cage::displaced(Vec3::new(100_000., 0., 0.), X).is_err()),
    ]);
    let cube = cage::build(Primitive::Box, DIMS, [1; 3], [0.; 2], &[]).expect("orientable cube");
    row("control-offset", cage::offset_controls(&cube.points, &cube.faces, -0.25).expect("area-weighted normals").into_iter().flat_map(xyz));

    let points = [Vec3::new(3., -3., -2.), Vec3::new(11., -3., 6.), Vec3::new(8., -3., 1.),
        Vec3::new(6., -3., 3.), Vec3::new(7., 0., 2.), Vec3::new(7., -6., 2.)];
    row("fitted-line", cage::project(&points[..4], Projection::Line, None, None).expect("principal line").into_iter().flat_map(xyz));
    row("fitted-plane", cage::project(&points, Projection::Plane, None, None).expect("principal plane").into_iter().flat_map(xyz));
    row("authored-plane", cage::project(&points, Projection::Plane, Some(Z), Some(Vec3::new(0., 0., 5.)))
        .expect("authored plane").into_iter().flat_map(xyz));
    row("projection-refusals", [
        flag(cage::project(&[O, O], Projection::Line, None, None).is_err()),
        flag(cage::project(&[X, -X, Y, -Y], Projection::Line, None, None).is_err()),
        flag(cage::project(&[O, X, X * 2.], Projection::Plane, None, None).is_err()),
        flag(cage::project(&[O, X, Y], Projection::Plane, Some(O), None).is_err()),
    ]);
    let seam = [[0., 0., 0., 1.], [2., 3., 0., 2.], [4., 0., 0., 1.]];
    row("ruled-strip", cage::ruled_strip(&seam, displacement).expect("transverse regular seam").into_iter().flatten());
    row("ruled-refusals", [
        flag(cage::ruled_strip(&seam, X).is_err()),
        flag(cage::ruled_strip(&[[0., 0., 0., 1.], [5., 0., 0., 1.], [4., 0., 0., 1.]], Z).is_err()),
        flag(cage::ruled_strip(&[[0., 0., 0., 1.], [1., 0., 0., 0.]], Z).is_err()),
    ]);
}
