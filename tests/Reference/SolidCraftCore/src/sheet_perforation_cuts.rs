// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures pinned developed perforation cut plans and clearance refusals.

use serde_json::{Value, json};
use solidcore_ops::develop::{HoleBend, HoleRefusal, cut_holes, zone_middle};
use solidcore_record::{
    Loop2, Region2, Seg2, Vec2,
    develop::{HolePanel, Rigid3},
};

mod sheet_perforation_fixture;

type Cut = ((Vec2, f64), u64, bool);

fn v(x: f64, y: f64) -> Vec2 { Vec2::new(x, y) }
fn p(point: Vec2) -> [f64; 2] { [point.x, point.y] }

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region2 {
    Region2 { outer: Loop2::polygon(&[v(x0, y0), v(x1, y0), v(x1, y1), v(x0, y1)]), holes: vec![] }
}

fn encode_loop(loop_: &Loop2) -> Value {
    json!(loop_.segs.iter().map(|segment| match *segment {
        Seg2::Line { a, b } => json!(["line", p(a), p(b)]),
        Seg2::Arc { center, radius, start, sweep } => json!(["arc", p(center), radius, start, sweep]),
        Seg2::Cubic { p0, p1, p2, p3 } => json!(["cubic", p(p0), p(p1), p(p2), p(p3)]),
        _ => unreachable!(),
    }).collect::<Vec<_>>())
}

fn encode_region(region: &Region2) -> Value {
    json!({ "outer": encode_loop(&region.outer), "holes": region.holes.iter().map(encode_loop).collect::<Vec<_>>() })
}

fn cut(key: &str, flags: &[bool], material: &[(usize, Region2)], bends: &[HoleBend], holes: &[Cut], keep_out: &[Region2]) {
    let panels: Vec<_> = flags.iter().map(|&planar| HolePanel { planar, place: None }).collect();
    let result = match cut_holes(&panels, material, bends, holes, keep_out) {
        Ok(cuts) => json!({ "cuts": cuts.iter().map(|item| item.as_ref().map(|(panel, outline)| json!([panel, encode_loop(outline)])))
            .collect::<Vec<_>>() }),
        Err(HoleRefusal::Meet { fields }) => json!({ "refusal": "Meet", "fields": fields }),
        Err(HoleRefusal::KeepOut { field }) => json!({ "refusal": "KeepOut", "fields": [field] }),
        Err(other) => json!({ "refusal": format!("{other:?}"), "fields": [] }),
    };
    let observation = json!({ "panels": flags, "material": material.iter().map(|(i, g)| json!([i, encode_region(g)])).collect::<Vec<_>>(),
        "bends": bends.iter().map(|bend| json!({ "angle": bend.bent.angle(), "region": encode_region(&bend.zone.region),
            "near": bend.zone.near.map(p), "far": bend.zone.far.map(p), "panels": bend.zone.panels,
            "tabs": bend.tabs.iter().map(|(g, i)| json!([i, encode_region(g)])).collect::<Vec<_>>() })).collect::<Vec<_>>(),
        "holes": holes.iter().map(|&((c, r), field, requested)| json!([p(c), r, field, requested])).collect::<Vec<_>>(),
        "keepOut": keep_out.iter().map(encode_region).collect::<Vec<_>>(), "result": result });
    println!("record\t{key}\t{observation}");
}

fn bracket_bend() -> HoleBend {
    let (flat, folded) = sheet_perforation_fixture::bracket(true, 0.5, Rigid3::IDENTITY);
    HoleBend { zone: flat.zones[0].clone(), bent: folded.bends[0].unwrap(), tabs: vec![] }
}

fn circle(x: f64, y: f64, radius: f64, field: u64) -> Cut { ((v(x, y), radius), field, true) }

fn main() {
    let mut base = rect(-100., 5., 100., 60.);
    base.holes.push(Loop2::circle(v(20., 30.), 3.));
    let materials = [(0, base), (1, rect(-100., -40., 100., 5.))];
    let panels = [true, true];
    let bend = bracket_bend();
    let middle = zone_middle(&bend.zone);
    let center: Cut = ((middle, 0.4), 7, true);
    let on_panel = circle(50., 40., 1., 7);
    let none = ((v(54., 40.), 1.), 8, false);
    cut("flat-bend-and-mass-only", &panels, &materials, std::slice::from_ref(&bend), &[on_panel, center, none], &[]);
    cut("hole-empty-panel-region", &panels, &materials, &[], &[circle(20., 30., 1., 7), circle(110., 40., 1., 8)], &[]);
    cut("rolled-panel-excluded", &[true, false], &materials, &[], &[on_panel, circle(10., -20., 1., 7)], &[]);
    cut("two-flat-panels", &panels, &materials, &[], &[on_panel, circle(10., -20., 1., 7)], &[]);
    cut("invalid-mass-only-hole", &panels, &materials, &[], &[on_panel, ((v(10., 20.), 0.), 8, false)], &[]);
    cut("same-field-overlap", &panels, &materials, &[], &[on_panel, circle(51., 40., 1., 7)], &[]);
    cut("different-fields-touch", &panels, &materials, &[], &[on_panel, circle(52., 40., 1., 2)], &[]);
    cut("different-fields-clear", &panels, &materials, &[], &[on_panel, circle(52.000003, 40., 1., 2)], &[]);
    cut("grid-cell-contact", &panels, &materials, &[],
        &[circle(49.99999975, 40., 1., 1), circle(52.00000025, 40., 1., 2)], &[]);
    cut("grid-size-pair-contact", &panels, &materials, &[],
        &[circle(-52.1, 40., 2., 9), circle(-50.0000001, 40., 0.1, 3)], &[]);
    cut("keep-out-before-field-contact", &panels, &materials, &[], &[on_panel, circle(52., 40., 1., 2)],
        &[rect(50.5, 30., 53., 50.)]);
    cut("keep-out-just-clear", &panels, &materials, &[], &[on_panel], &[rect(51.000002, 30., 54., 50.)]);
    let rounded = Region2 { outer: Loop2::circle(v(52.1, 40.), 1.25), holes: vec![] };
    cut("circular-keep-out", &panels, &materials, &[], &[on_panel], &[rounded]);

    let cubic = Region2 { outer: Loop2 { segs: vec![
        Seg2::Line { a: v(0., 5.), b: v(10., 5.) },
        Seg2::Cubic { p0: v(10., 5.), p1: v(10., 25.), p2: v(0., 25.), p3: v(0., 5.) },
    ] }, holes: vec![] };
    cut("cubic-keep-out-reached", &panels, &materials, &[], &[circle(5., 20.99, 1., 4)], std::slice::from_ref(&cubic));
    cut("cubic-keep-out-clear-under-control-hull", &panels, &materials, &[], &[circle(5., 21.01, 1., 4)], &[cubic]);

    let mut tabbed = bend.clone();
    tabbed.tabs.push((rect(middle.x - 1., middle.y - 1., middle.x + 1., middle.y + 1.), 1));
    cut("bend-tab-excluded", &panels, &materials, &[tabbed], &[center], &[]);
    cut("two-bends-excluded", &panels, &materials, &[bend.clone(), bend.clone()], &[center], &[]);
    let mut degenerate = bend;
    degenerate.zone.near[1] = degenerate.zone.near[0];
    cut("zero-length-zone-ignored", &panels, &materials, &[degenerate], &[center], &[]);
}
