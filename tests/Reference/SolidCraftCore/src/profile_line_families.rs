// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::profile::{Mark, clip_line_family, dot_region};
use solidcore_record::profile::line_family::LineFamily;
use solidcore_record::{Loop2, Region2, Seg2, Vec2};
use std::f64::consts::{PI, TAU};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn marks(key: &str, families: &[LineFamily], region: &Region2) {
    match clip_line_family(families, region) {
        Ok(marks) => row(key, std::iter::once(marks.len() as f64).chain(marks.into_iter().flat_map(|mark| match mark {
            Mark::Line { a, b } => [0., a.x, a.y, b.x, b.y],
            Mark::Dot { at } => [1., at.x, at.y, at.x, at.y],
        }))),
        Err(error) => panic!("{key}: {error}"),
    }
}

fn flag(value: bool) -> f64 {
    if value { 1. } else { 0. }
}

fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop2 {
    Loop2::polygon(&[Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)])
}

fn arc(center: Vec2, radius: f64, start: f64, sweep: f64) -> Seg2 {
    Seg2::Arc { center, radius, start, sweep }
}

fn region(segs: Vec<Seg2>) -> Region2 {
    Region2 { outer: Loop2 { segs }, holes: vec![] }
}

fn main() {
    let origin = Vec2::new(0., 0.);
    let solid = LineFamily { angle: 0., origin, delta_x: 0., delta_y: 1., dashes: vec![] };
    let dashed = LineFamily { delta_x: -0.5, delta_y: -1., dashes: vec![1., 0., 0., -1.], ..solid.clone() };
    let rectangle_with_hole = Region2 { outer: rectangle(-3., -2., 4., 3.), holes: vec![rectangle(-1., -0.5, 2., 1.5)] };
    marks("polygon", std::slice::from_ref(&solid), &rectangle_with_hole);
    marks("signed-dashes", std::slice::from_ref(&dashed), &rectangle_with_hole);
    marks("family-order", &[dashed, solid.clone()], &rectangle_with_hole);

    let disk = region(vec![arc(origin, 4., 0., TAU)]);
    marks("disk", std::slice::from_ref(&solid), &disk);
    marks("reversed-full-arc", std::slice::from_ref(&solid), &region(vec![arc(origin, 4., TAU, -TAU)]));
    let annulus = Region2 {
        outer: Loop2 { segs: vec![arc(origin, 4., PI, PI), arc(origin, 4., 0., PI)] },
        holes: vec![Loop2 { segs: vec![arc(origin, 2., PI, -PI), arc(origin, 2., TAU, -PI)] }],
    };
    marks("annulus", std::slice::from_ref(&solid), &annulus);
    marks("empty-span", &[], &disk);
    marks("negative-dashes", &[LineFamily { dashes: vec![-1., -2.], ..solid.clone() }], &rectangle_with_hole);

    let gap = Region2 {
        outer: Loop2 { segs: vec![
            Seg2::Line { a: origin, b: Vec2::new(2., 0.) },
            Seg2::Line { a: Vec2::new(2., 1e-15), b: Vec2::new(0., 2.) },
            Seg2::Line { a: Vec2::new(0., 2.), b: origin },
        ] },
        holes: vec![],
    };
    let mixed = region(vec![arc(origin, 1., 0., PI), Seg2::Line { a: Vec2::new(-1., 0.), b: Vec2::new(1., 0.) }]);
    let shifted = region(vec![arc(origin, 4., 0.125, TAU)]);
    let wrong_reverse = region(vec![arc(origin, 4., 0., -TAU)]);
    let rotated_halves = region(vec![arc(origin, 4., 0.125, PI), arc(origin, 4., 0.125 + PI, PI)]);
    let near_seam = region(vec![arc(origin, 4., 0., PI), arc(origin, 4., PI + 1e-14, PI)]);
    let mut eccentric = disk.clone();
    eccentric.holes.push(Loop2 { segs: vec![arc(Vec2::new(0.25, 0.), 1., 0., TAU)] });
    let mut ring_multiple_holes = annulus.clone();
    ring_multiple_holes.holes.push(annulus.holes[0].clone());
    let mut ring_outside = disk.clone();
    ring_outside.holes.push(Loop2 { segs: vec![arc(origin, 4., 0., TAU)] });
    let beyond_extent = region(vec![arc(Vec2::new(1e5, 0.), 1e-12, 0., TAU)]);
    row("boundary-refusals", [&gap, &mixed, &shifted, &wrong_reverse, &rotated_halves, &near_seam,
        &eccentric, &ring_multiple_holes, &ring_outside, &beyond_extent].into_iter()
        .map(|boundary| flag(clip_line_family(&[], boundary).is_err())));

    let invalid = [
        vec![LineFamily { delta_y: -0., ..solid.clone() }],
        vec![LineFamily { dashes: vec![0., -0.], ..solid.clone() }],
        vec![LineFamily { dashes: vec![1.; 7], ..solid.clone() }],
        vec![LineFamily { angle: 1e6 + 1., ..solid.clone() }],
        vec![LineFamily { origin: Vec2::new(f64::NAN, 0.), ..solid.clone() }],
        vec![LineFamily { delta_y: 1e-5, ..solid.clone() }],
        vec![solid.clone(); 65],
    ];
    row("family-refusals", invalid.iter().map(|families| flag(clip_line_family(families, &disk).is_err())));
    let over_pieces = region(vec![Seg2::Line { a: origin, b: Vec2::new(1., 0.) }; 8193]);
    row("input-pieces", [flag(clip_line_family(&[], &over_pieces).is_err())]);

    let dot = dot_region(Vec2::new(2., -3.), 0.5).unwrap();
    let mut values = vec![dot.outer.segs.len() as f64, dot.holes.len() as f64];
    for seg in &dot.outer.segs {
        let Seg2::Arc { center, radius, start, sweep } = seg else { panic!("expected a semicircle"); };
        values.extend([center.x, center.y, *radius, *start, *sweep]);
    }
    row("dot-profile", values);
    row("dot-representability", [
        dot_region(origin, 0.), dot_region(origin, -1.), dot_region(origin, f64::INFINITY),
        dot_region(Vec2::new(f64::NAN, 0.), 1.), dot_region(Vec2::new(1e20, 0.), 1.),
    ].iter().map(|result| flag(result.is_none())));
}
