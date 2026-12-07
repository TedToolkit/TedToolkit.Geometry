// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures bead footprint placement and flat line containment.

use serde_json::{Value, json};
use solidcore_ops::develop::{bead_against, segment_in_region};
use solidcore_record::{Loop2, Region2, Seg2, Vec2, develop::{Bead, BeadSection}};

fn v(x: f64, y: f64) -> Vec2 { Vec2::new(x, y) }
fn p(point: Vec2) -> [f64; 2] { [point.x, point.y] }

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop2 {
    Loop2::polygon(&[v(x0, y0), v(x1, y0), v(x1, y1), v(x0, y1)])
}

fn encode_loop(loop_: &Loop2) -> Value {
    json!(loop_.segs.iter().map(|segment| match *segment {
        Seg2::Line { a, b } => json!(["line", p(a), p(b)]),
        Seg2::Arc { center, radius, start, sweep } => json!(["arc", p(center), radius, start, sweep]),
        Seg2::Cubic { p0, p1, p2, p3 } => json!(["cubic", p(p0), p(p1), p(p2), p(p3)]),
        _ => unreachable!(),
    }).collect::<Vec<_>>())
}

fn cap(x: f64, y: f64) -> Loop2 {
    Loop2 { segs: vec![
        Seg2::Line { a: v(x, y), b: v(x + 4., y) },
        Seg2::Cubic { p0: v(x + 4., y), p1: v(x + 4., y + 7.), p2: v(x, y + 7.), p3: v(x, y) },
    ] }
}

fn compare(key: &str, outline: &Loop2, clearance: f64) {
    let bead = Bead { panel: 0, a: v(0., 0.), b: v(0., 20.), far: false,
        section: BeadSection { depth: 3., width: 18., angle: 0.7, base_radius: 1.2, crown_radius: 1.3, end_length: 5. } };
    let result = match bead_against(&bead, 1., outline, clearance) {
        Ok(relation) => json!({ "relation": format!("{relation:?}") }),
        Err(refusal) => json!({ "refusal": format!("{refusal:?}") }),
    };
    let observation = json!({ "outline": encode_loop(outline), "clearance": clearance, "result": result });
    println!("record\t{key}\t{observation}");
}

fn contained(key: &str, region: &Region2, start: Vec2, end: Vec2) {
    let result = segment_in_region(region, start, end);
    let observation = json!({ "outer": encode_loop(&region.outer), "holes": region.holes.iter().map(encode_loop).collect::<Vec<_>>(),
        "line": [p(start), p(end)], "result": result });
    println!("record\t{key}\t{observation}");
}

fn main() {
    let other = rect(10.5, 4., 14., 15.);
    compare("outside-with-gap", &other, 0.25);
    compare("clearance-meets-edge", &other, 1.2);
    compare("negative-clearance", &other, -1.);
    compare("threshold-circle", &Loop2::circle(v(11., 10.), 1.5), 0.1);
    compare("inside-rectangle", &rect(-15., -10., 15., 30.), 0.5);
    compare("around-circle", &Loop2::circle(v(0., 10.), 3.), 0.5);
    compare("crosses-rectangle", &rect(8., 12., 15., 25.), 0.);
    compare("cubic-crosses-grown", &cap(10.5, 8.), 1.2);
    compare("cubic-clear-with-gap", &cap(10.5, 8.), 0.25);
    compare("around-cubic", &cap(-2., 8.), 0.2);
    compare("empty-outline", &Loop2::default(), 0.);
    compare("nonfinite-clearance", &other, f64::NAN);

    let circle = Region2 { outer: rect(0., 0., 10., 10.), holes: vec![Loop2::circle(v(5., 5.), 1.)] };
    contained("segment-in-material", &circle, v(1., 1.), v(9., 2.));
    contained("segment-through-circle", &circle, v(2., 5.), v(8., 5.));
    contained("segment-touches-circle", &circle, v(2., 6.), v(8., 6.));
    contained("segment-ends-in-circle", &circle, v(1., 1.), v(5., 5.));
    contained("segment-start-on-outer", &circle, v(0., 3.), v(3., 3.));
    let notched = Region2 { outer: Loop2::polygon(&[
        v(0., 0.), v(10., 0.), v(10., 10.), v(6., 10.), v(6., 4.), v(4., 4.), v(4., 10.), v(0., 10.),
    ]), holes: vec![] };
    contained("segment-crosses-notch", &notched, v(2., 6.), v(8., 6.));
    let cubic = Region2 { outer: rect(-10., -10., 10., 10.), holes: vec![cap(-2., 0.)] };
    contained("segment-through-cubic", &cubic, v(-5., 3.), v(5., 3.));
    contained("segment-above-cubic", &cubic, v(-5., 5.5), v(5., 5.5));
}
