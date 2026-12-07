// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::frame_member::{self as member, Failure, Piece, Refusal, Segment};
use solidcore_record::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, TAU};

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
fn plane_values(plane: Plane) -> impl Iterator<Item = f64> {
    xyz(plane.origin).into_iter().chain(xyz(plane.x)).chain(xyz(plane.y))
}

fn piece_values(piece: Piece) -> impl Iterator<Item = f64> {
    let d = piece.data();
    let segment = match d.segment {
        Segment::Line { a, b } => [0., a.x, a.y, a.z, b.x, b.y, b.z, 0., 0., 0., 0.],
        Segment::Arc { a, center, axis, angle } =>
            [1., a.x, a.y, a.z, center.x, center.y, center.z, axis.x, axis.y, axis.z, angle],
    };
    xyz(d.a).into_iter().chain(xyz(d.b)).chain(xyz(d.t0)).chain(xyz(d.t1))
        .chain([piece.line_length().unwrap().unwrap_or(-1.)]).chain(segment)
}

fn issue<T>(result: Result<T, Failure>) -> [f64; 2] {
    let (code, index) = match result {
        Ok(_) => (0, None),
        Err(Failure::Geometry(error)) => match error {
            Refusal::Line => (1, None),
            Refusal::Arc => (2, None),
            Refusal::Frame => (3, None),
            Refusal::Connection(i) => (4, Some(i)),
            Refusal::Tangency(i) => (5, Some(i)),
            Refusal::Closed => (6, None),
            Refusal::Bend(i) => (7, Some(i)),
            Refusal::Profile => (8, None),
            Refusal::Count => (9, None),
        },
        Err(Failure::Kernel(error)) => panic!("unexpected guarded error {error:?}"),
    };
    [code as f64, index.map_or(-1., |i| i as f64)]
}

fn compound() -> [Piece; 4] {
    let v = Vec3::new;
    [
        member::line(v(100., -200., 0.), v(100., 0., 0.)).unwrap(),
        member::spatial_arc(v(100., 0., 0.), v(0., 100., 0.), O, Z, 100.).unwrap(),
        member::spatial_arc(v(0., 100., 0.), v(-100., 100., 100.), v(0., 100., 100.), Y, 100.).unwrap(),
        member::line(v(-100., 100., 100.), v(-100., 100., 300.)).unwrap(),
    ]
}

fn planar_region(segs: Vec<Seg2>) -> Region2 {
    Region2 { outer: Loop2 { segs }, holes: vec![] }
}

fn rectangle(half_width: f64) -> Region2 {
    let corners = [Vec2::new(-half_width, -2.), Vec2::new(half_width, -2.),
        Vec2::new(half_width, 2.), Vec2::new(-half_width, 2.)];
    planar_region((0..4).map(|i| Seg2::Line { a: corners[i], b: corners[(i + 1) % 4] }).collect())
}

fn circle(radius: f64) -> Region2 {
    planar_region(vec![Seg2::Arc { center: Vec2::ZERO, radius, start: 0., sweep: TAU }])
}

fn main() {
    let v = Vec3::new;
    let planar = Plane { origin: v(3., -2., 4.), ..Plane::XZ };
    let planar_line = member::planar(&planar, &Seg2::Line { a: Vec2::new(-2., 4.), b: Vec2::new(3., -3.) }).unwrap();
    let planar_arc = member::planar(&planar, &Seg2::Arc { center: Vec2::new(1., 2.), radius: 2.5,
        start: 0.4, sweep: -1.2 }).unwrap();
    let retained = member::retained_line(v(2., 4., 6.), v(4., 3., 8.), [1.5, -0.5]).unwrap();
    let major = member::spatial_arc(X * 3., Y * 3., O, -Z, 3.).unwrap();
    row("defined-pieces", [planar_line, planar_arc, retained, major].into_iter().flat_map(piece_values));
    let expected = compound();
    let reversed_arc = member::spatial_arc(expected[2].data().b, expected[2].data().a, v(0., 100., 100.), -Y, 100.).unwrap();
    let mut path = [member::line(expected[0].data().b, expected[0].data().a).unwrap(), expected[1], reversed_arc, expected[3]];
    member::orient(&mut path).unwrap();
    row("oriented-compound", path.into_iter().flat_map(piece_values));
    row("piece-roundtrip", path.into_iter().map(|piece| flag(Piece::from_data(&piece.data()).unwrap() == piece)));
    let mut bad_arc = path[1].data();
    bad_arc.a = v(0., 0., 5.);
    let mut bad_line = path[0].data();
    bad_line.t0 = v(0., 1. - 5e-10, 0.);
    let mut bad_axis = path[1].data();
    if let Segment::Arc { a, center, axis, angle } = bad_axis.segment {
        bad_axis.segment = Segment::Arc { a, center, axis: axis * 2., angle };
    }
    row("piece-refusals", [
        issue(member::line(O, X * 1e-6)), issue(member::line(O, X * 1.00000001e9)),
        issue(member::spatial_arc(X, Y, O, Z, f64::NAN)),
        issue(member::spatial_arc(X, Y, O, Z * 2., 1.)),
        issue(member::spatial_arc(X * 1e6, Y * (1e6 + 0.5), O, Z, 1e6)),
        issue(member::spatial_arc(X * 1e6, Y * 1e6 + X * 0.5, O, Z, 1e6)),
        issue(member::retained_line(O, X, [0., f64::INFINITY])),
        issue(Piece::from_data(&bad_arc)), issue(Piece::from_data(&bad_line)), issue(Piece::from_data(&bad_axis)),
    ].into_iter().flatten());

    let mut unordered = expected;
    unordered.swap(1, 2);
    let mut corner = [member::line(O, X).unwrap(), member::line(X, X + Y).unwrap()];
    let endpoints = [X, Y, -X, -Y];
    let mut closed: [Piece; 4] = std::array::from_fn(|i|
        member::spatial_arc(endpoints[i], endpoints[(i + 1) % 4], O, Z, 1.).unwrap());
    row("path-refusals", [issue(member::orient(&mut unordered)), issue(member::orient(&mut corner)),
        issue(member::orient(&mut closed)), issue(member::orient(&mut [])),
        issue(member::orient(&mut vec![path[0]; 1001]))].into_iter().flatten());

    let seeds = [(v(0., 2., 0.), 0.), (v(1e-8, 0., 1.), 0.4), (v(1e-5, 0., 1.), -0.4), (v(1., 2., 3.), 1.7)];
    row("section-axes", seeds.into_iter().flat_map(|(d, turn)| {
        let (x, y) = member::member_axes(d, turn).unwrap().unwrap();
        xyz(x).into_iter().chain(xyz(y))
    }));
    row("axis-refusals", [flag(member::member_axes(O, 0.).unwrap().is_none()),
        flag(member::member_axes(Z, f64::NAN).unwrap().is_none())]);
    let [start, end] = member::terminal_planes(&path, Vec2::new(3., 7.), 0.).unwrap();
    row("terminal-planes", plane_values(start).chain(plane_values(end))
        .chain(plane_values(member::section_plane(&path[0], Vec2::new(2., -1.), FRAC_PI_4).unwrap())));
    path.reverse();
    member::orient(&mut path).unwrap();
    row("reverse-terminal-planes", member::terminal_planes(&path, Vec2::ZERO, 0.).unwrap().into_iter().flat_map(plane_values));
    row("terminal-refusals", [
        issue(member::terminal_planes(&[], Vec2::ZERO, 0.)),
        issue(member::terminal_planes(&path, Vec2::new(f64::NAN, 0.), 0.)),
        issue(member::section_plane(&path[0], Vec2::ZERO, f64::INFINITY)),
    ].into_iter().flatten());

    let mixed = planar_region(vec![
        Seg2::Conic { a: Vec2::new(-9., 0.), apex: Vec2::new(-8., 4.), b: Vec2::new(0., 6.), w: 0.55 },
        Seg2::Cubic { p0: Vec2::new(0., 6.), p1: Vec2::new(5., 7.), p2: Vec2::new(14., 2.), p3: Vec2::new(8., 0.) },
        Seg2::Line { a: Vec2::new(8., 0.), b: Vec2::new(-9., 0.) },
    ]);
    let bad = planar_region(vec![Seg2::Conic { a: Vec2::ZERO, apex: Vec2::new(1., 1.), b: Vec2::new(1., 0.), w: 0. }]);
    row("bend-clearance", [
        issue(member::check_bend_clearance(&expected, &rectangle(10.), Vec2::ZERO, 0.)),
        issue(member::check_bend_clearance(&expected, &rectangle(101.), Vec2::ZERO, 0.)),
        issue(member::check_bend_clearance(&expected, &rectangle(10.), Vec2::new(-91., 0.), 0.)),
        issue(member::check_bend_clearance(&expected, &mixed, Vec2::ZERO, FRAC_PI_4)),
        issue(member::check_bend_clearance(&expected[..1], &bad, Vec2::ZERO, 0.)),
        issue(member::check_bend_clearance(&expected[..1], &planar_region(vec![]), Vec2::ZERO, 0.)),
        issue(member::check_bend_clearance(&expected, &rectangle(10.), Vec2::new(f64::NAN, 0.), 0.)),
    ].into_iter().flatten());
    row("round-clearance", [0., FRAC_PI_4, FRAC_PI_2].into_iter().flat_map(|turn| {
        [80., 100., 99.9981].into_iter().flat_map(move |radius|
            issue(member::check_bend_clearance(&expected[1..2], &circle(radius), Vec2::ZERO, turn)))
    }));
}
