// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures perforation identity, panel chart line placement and planar direction thresholds.

use serde_json::json;
use solidcore::develop::same_circle;
use solidcore_ops::develop::{Rigid3Ops, zones_cross};
use solidcore_record::{Region2, Vec2, Vec3, develop::{Rigid3, Zone}};

mod sheet_perforation_fixture;

fn v(x: f64, y: f64) -> Vec2 { Vec2::new(x, y) }
fn p(point: Vec2) -> [f64; 2] { [point.x, point.y] }
fn p3(point: Vec3) -> [f64; 3] { [point.x, point.y, point.z] }

fn identify(key: &str, first: (Vec2, f64), second: (Vec2, f64), tolerance: f64) {
    let kernel = |point: Vec2| solidcore::math::Vec2::new(point.x, point.y);
    let result = same_circle((kernel(first.0), first.1), (kernel(second.0), second.1), tolerance);
    let observation = json!({ "a": [p(first.0), first.1], "b": [p(second.0), second.1], "tolerance": tolerance, "result": result });
    println!("record\t{key}\t{observation}");
}

fn line(key: &str, panel: usize, root: Rigid3, depth: f64, normal_local: Vec3) {
    let (_, folded) = sheet_perforation_fixture::bracket(true, 0.5, root);
    let frame = folded.places.get(panel).copied().flatten().unwrap_or(root);
    let origin = frame.point(Vec3::new(2., 4., depth));
    let normal = frame.vector(normal_local);
    let start = frame.point(Vec3::new(3., -5., depth));
    let end = frame.point(Vec3::new(8., 7., depth));
    let result = folded.line_in_chart(panel, 2., origin, normal, start, end).map(|(a, b, far)| json!([p(a), p(b), far]));
    let observation = json!({ "panel": panel, "root": [p3(root.shift), p3(root.x), p3(root.y)], "origin": p3(origin),
        "normal": p3(normal), "start": p3(start), "end": p3(end), "result": result });
    println!("record\t{key}\t{observation}");
}

fn directions(key: &str, length: f64, end: Vec2) {
    let zone = |tail: Vec2| Zone {
        joint: 0, region: Region2::default(), near: [v(0., 0.), tail], far: [v(0., 3.), v(tail.x, tail.y + 3.)], panels: [0, 1],
    };
    let a = zone(v(length, 0.));
    let b = zone(end);
    let observation = json!({ "first": a.near.map(p), "second": b.near.map(p), "result": zones_cross(&a, &b) });
    println!("record\t{key}\t{observation}");
}

fn main() {
    let hole = (v(1., 3.), 2.);
    identify("same-perforation", hole, hole, 0.125);
    identify("near-center-and-radius", hole, (v(1.0625, 3.), 2.0625), 0.125);
    identify("center-at-limit", hole, (v(1.125, 3.), 2.), 0.125);
    identify("radius-at-limit", hole, (v(1., 3.), 2.125), 0.125);
    identify("zero-tolerance", hole, hole, 0.);
    identify("nonfinite-center", hole, (v(f64::NAN, 3.), 2.), 0.125);
    identify("nonfinite-tolerance", hole, hole, f64::NAN);

    let aligned = Rigid3::IDENTITY;
    let oblique = Rigid3 { x: Vec3::new(0.8, 0.6, 0.), y: Vec3::new(-0.36, 0.48, 0.8),
        z: Vec3::new(0.48, -0.64, 0.6), shift: Vec3::new(61., -48., 39.) };
    line("near-panel-line", 0, aligned, 0., Vec3::new(0., 0., 1.));
    line("opposed-normal-far-line", 0, aligned, 2., Vec3::new(0., 0., -1.));
    line("tilted-root-flange-line", 1, oblique, 2., Vec3::new(0., 0., 1.));
    line("too-far-from-sheet-face", 0, aligned, 0.000_001_1, Vec3::new(0., 0., 1.));
    line("within-sheet-face-tolerance", 0, aligned, 0.000_000_9, Vec3::new(0., 0., 1.));
    line("oblique-drawing-plane", 0, aligned, 0., Vec3::new(1., 0., 0.));
    line("missing-sheet-panel", 5, aligned, 0., Vec3::new(0., 0., 1.));

    directions("direction-below-length-floor", 0.999_999_9e-9, v(0., 2.));
    directions("direction-at-length-floor", 1e-9, v(0., 2.));
    directions("direction-above-length-floor", 1.000_000_1e-9, v(0., 2.));
    directions("nearly-parallel-directions", 1., v(1., 0.999e-6));
    directions("crossing-near-parallel-directions", 1., v(1., 1.001e-6));
}
