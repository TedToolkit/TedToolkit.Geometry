// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures pinned developed corner-tail geometry and construction parents.

use serde_json::{Value, json};
use solidcore_ops::develop::{
    CornerTailWithHistory, retarget_corner_tail_with_history, set_back_past_with_history,
};
use solidcore_record::{Loop2, Region2, Seg2, Vec2};

fn v(x: f64, y: f64) -> Vec2 { Vec2::new(x, y) }
fn p(point: Vec2) -> [f64; 2] { [point.x, point.y] }

fn region(points: &[[f64; 2]]) -> Region2 {
    let points: Vec<_> = points.iter().map(|&[x, y]| v(x, y)).collect();
    Region2 { outer: Loop2::polygon(&points), holes: vec![] }
}

fn encode_loop(loop_: &Loop2) -> Value {
    json!(loop_.segs.iter().map(|segment| match *segment {
        Seg2::Line { a, b } => json!(["line", p(a), p(b)]),
        Seg2::Arc { center, radius, start, sweep } => json!(["arc", p(center), radius, start, sweep]),
        _ => unreachable!(),
    }).collect::<Vec<_>>())
}

fn encode_region(region: &Region2) -> Value {
    json!({ "outer": encode_loop(&region.outer), "holes": region.holes.iter().map(encode_loop).collect::<Vec<_>>() })
}

fn encode_edit(out: &CornerTailWithHistory) -> Value {
    let parents: Vec<_> = out.outer.iter().map(|parents| parents.map(|slots| slots.into_iter().flatten()
        .map(|parent| json!([parent.segment, parent.whole])).collect::<Vec<_>>())).collect();
    json!({ "region": encode_region(&out.region), "parents": parents })
}

fn setback(key: &str, region: &Region2, start: f64, distance: f64) {
    let origin = v(0., 0.);
    let direction = v(0., 1.);
    let inward = v(1., 0.);
    let result = set_back_past_with_history(region, origin, direction, 10., start, inward, distance);
    let observation = json!({ "input": encode_region(region), "origin": p(origin), "direction": p(direction),
        "inward": p(inward), "rise": 10., "start": start, "distance": distance,
        "result": result.as_ref().map(encode_edit) });
    println!("record\t{key}\t{observation}");
}

fn retarget(key: &str, region: &Region2, edge: [Vec2; 2], anchor: [Vec2; 2], old: f64, new: f64) {
    let result = match retarget_corner_tail_with_history(region, edge, anchor[0], anchor[1], 10., old, new) {
        Ok(out) => encode_edit(&out),
        Err(refusal) => json!({ "refusal": format!("{refusal:?}") }),
    };
    let observation = json!({ "input": encode_region(region), "edge": edge.map(p), "anchor": anchor.map(p),
        "length": 10., "old": old, "new": new, "result": result });
    println!("record\t{key}\t{observation}");
}

fn reverse(region: &Region2) -> Region2 {
    Region2 { outer: reverse_loop(&region.outer), holes: region.holes.clone() }
}

fn reverse_loop(loop_: &Loop2) -> Loop2 {
    Loop2 { segs: loop_.segs.iter().rev().map(|segment| match *segment {
        Seg2::Line { a, b } => Seg2::Line { a: b, b: a },
        Seg2::Arc { center, radius, start, sweep } => Seg2::Arc { center, radius, start: start + sweep, sweep: -sweep },
        _ => unreachable!(),
    }).collect() }
}

fn main() {
    let mut panel = region(&[[0., 0.], [10., 0.], [10., 10.], [0., 10.]]);
    panel.holes.push(reverse_loop(&Loop2::circle(v(5., 5.), 1.)));
    setback("setback-reverse-side-with-hole", &panel, 4., 1.);
    setback("setback-forward-side-with-hole", &reverse(&panel), 4., 1.);
    setback("setback-consumes-carrier", &panel, 4., 10.);
    let triangle = region(&[[0., 0.], [0., 10.], [10., 0.]]);
    setback("setback-three-points-forward", &triangle, 4., 8.);
    setback("setback-three-points-reverse", &reverse(&triangle), 4., 8.);

    let anchor = [v(0., 0.), v(1., 0.)];
    let side = [v(0., 0.), v(0., 4.)];
    let stepped = set_back_past_with_history(&panel, side[0], v(0., 1.), 10., 4., v(1., 0.), 1.).unwrap().region;
    retarget("restore-reverse-side", &stepped, side, anchor, 1., 0.);
    retarget("restore-forward-side", &reverse(&stepped), side, anchor, 1., 0.);
    retarget("restore-and-retarget", &stepped, [side[1], side[0]], anchor, 1., 2.);
    retarget("restore-and-retarget-forward", &reverse(&stepped), side, anchor, 1., 2.);
    retarget("restore-and-consume-carrier", &stepped, side, anchor, 1., 10.);
    retarget("repeated-edge-endpoint", &panel, [v(0., 0.); 2], anchor, 0., 1.);
    retarget("side-parallel-to-bend", &panel, [v(0., 0.), v(5., 0.)], anchor, 0., 1.);
    retarget("retarget-other-bend-end", &panel, [v(10., 0.), v(10., 4.)], anchor, 0., 2.);

    let unrelated = region(&[[0., 0.], [0., 2.], [3., 2.], [3., 4.], [6., 0.]]);
    let modified = region(&[[0., 0.], [0., 2.], [0.5, 2.25], [0.5, 4.], [6., 0.]]);
    let short = [v(0., 0.), v(0., 2.)];
    retarget("unrelated-high-material", &unrelated, short, anchor, 0.5, 1.);
    retarget("modified-continuation-forward", &modified, short, anchor, 0.5, 1.);
    retarget("modified-continuation-reverse", &reverse(&modified), short, anchor, 0.5, 1.);

    let mut curved = stepped;
    curved.outer.segs[2] = Seg2::Arc {
        center: v(5.5, 10.), radius: 4.5, start: 0., sweep: std::f64::consts::PI,
    };
    retarget("curved-carrier-after-trim", &curved, side, anchor, 1., 2.);
}
