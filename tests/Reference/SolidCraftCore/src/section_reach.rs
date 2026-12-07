// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::geom::section_reach::{self as geometry, CutPlane};
use solidcore::Vec3;
use solidcore_ops::section_reach as section;
use solidcore_record::{Loop2, Plane, Region2, Seg2, Vec2, Vec3 as RecordVec3};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn main() {
    let half = [1., 2., 3.];
    let leg = CutPlane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Y };
    let tilt = CutPlane { origin: Vec3::new(7., 3., 1.), x: Vec3::new(0.6, 0.8, 0.), y: Vec3::Z };
    let opposite = CutPlane { origin: Vec3::new(1., 2., 1e-8), x: Vec3::X, y: -Vec3::Y };
    let center = Vec3::new(9., -2., 4.);
    row("box", [
        section::box_reach(half, [0.6, -0.8, 0.]),
        tilt.box_lowest(center, half),
    ].into_iter().chain(tilt.box_depths(center, half)));
    row("planes", [
        flag(geometry::faces_out_of(&leg, &opposite, 1e-7)),
        flag(geometry::faces_out_of(&leg, &opposite, 1e-9)),
        flag(geometry::faces_out_of(&leg, &leg, 1e-7)),
        flag(leg.past_middle(Vec3::new(3., 4., 5.), Vec3::new(6., 0., 0.))),
        flag(leg.past_middle(Vec3::new(3.1, 4., 5.), Vec3::new(6., 0., 0.))),
        flag(geometry::depth_span(&leg, Vec3::ZERO, Vec3::X, 1e-7).is_none()),
    ].into_iter().chain(
        geometry::depth_span(&leg, Vec3::new(0., 3., 0.), Vec3::new(5., 1., 0.), 1e-7).expect("ordered depths")));
    let face = CutPlane { origin: Vec3::new(0., 10., 0.), ..leg };
    row("jog-sides", geometry::spans_at_jog(&face, [
        [[2., 5.], [2., 1.]], [[2., 1.], [3., 1.]], [[2. + 1e-9, 6.], [2., 8.]],
    ], Vec3::new(2., 0., 0.), &leg, 1e-6).into_iter().flatten());
    let face_frame = Plane { origin: RecordVec3::new(0., 10., 0.), ..Plane::XY };
    let material = [Region2 {
        outer: Loop2 { segs: vec![Seg2::Line { a: Vec2::new(2., 5.), b: Vec2::new(2., 1.) },
            Seg2::Arc { center: Vec2::new(2., 3.), radius: 2., start: 0., sweep: 1. }] },
        holes: vec![Loop2 { segs: vec![Seg2::Line { a: Vec2::new(2. + 1e-9, 6.), b: Vec2::new(2., 8.) }] }],
    }];
    row("portable-jog", section::spans_at_jog(&face_frame, &material, RecordVec3::new(2., 0., 0.),
        &Plane::XY, 1e-6).into_iter().flatten());
    row("shifted-depths", geometry::depths_from(&leg, &tilt, &[[5., 6.], [10., 12.]]).into_iter().flatten());

    row("hatch-wide", section::hatch_origin([0., 1.], [[3., 1.], [-4., 12.], [0., 9.]], 10.));
    row("hatch-wrap", section::hatch_origin([1., 0.], [[1., 7.], [2., 7.]], 10.));
    row("hatch-equal", section::hatch_origin([1., 0.], [[0., 0.], [-5., 0.]], 10.));
    row("hatch-missing", section::hatch_origin([0., 1.], [[f64::NAN, 0.]], 10.));

    row("united", geometry::covered_spans(vec![[3., 4.], [1.05, 2.], [0., 1.]], 0.1).into_iter().flatten());
    row("shared", geometry::shared_spans(&[[0., 2.], [3., 4.]], &[[1., 3.5]]).into_iter().flatten());
    row("uncovered", geometry::uncovered_spans([0., 10.], &[[2., 3.], [3.05, 5.]], 0.1).into_iter().flatten());
    row("material", section::edge_material([4., 0.], Some(vec![[5., 6.], [2.05, 3.], [1., 2.]]), 0.1).into_iter().flatten());
    row("both", section::covered_on_both_sides([(false, [0., 4.]), (true, [1., 2.]), (true, [2.05, 6.])], 0.1)
        .into_iter().flatten().chain([flag(section::covered_on_both_sides([(true, [0., 4.])], 0.1).is_empty())]));
    let coverage = [[1., 4.]];
    let count = |edge| match edge {
        section::JogEdge::Kept => vec![0.],
        section::JogEdge::Omitted => vec![1.],
        section::JogEdge::Clipped(spans) => [vec![2.], spans.into_iter().flatten().collect()].concat(),
    };
    row("clipped", count(section::jog_edge([6., 5.], &coverage, 0.1)).into_iter()
        .chain(count(section::jog_edge([3.95, 1.05], &coverage, 0.1)))
        .chain(count(section::jog_edge([0., 6.], &coverage, 0.1))));

    let path = [[0., 0.], [5., 0.], [5., 0.001], [7., 0.001], [7., 4.], [9., 4.]];
    row("closed-jog", section::close_short_segments(&path, 0.001).into_iter().flatten());
    row("step-size", [section::inner_segment_within(&path, 0.001).expect("short step"),
        flag(section::inner_segment_within(&path, 0.0005).is_none())]);
    let stairs = [[0., 0.], [5., 0.], [5., 0.75], [9., 0.75], [9., 1.5], [12., 1.5]];
    row("accumulated", [section::accumulated_step(&stairs, 1.).expect("accumulated step")]);
}
