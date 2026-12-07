// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the geometric fields of the pinned developed bead outline.

use serde_json::json;
use solidcore_record::{Vec2, develop::{Bead, BeadSection, Rigid2, Rigid3}};

mod sheet_perforation_fixture;

fn p(point: Vec2) -> [f64; 2] { [point.x, point.y] }

fn probe(key: &str, bead: Bead, mirror: bool, placement: Rigid2) {
    let (flat, folded) = if placement == Rigid2::IDENTITY {
        sheet_perforation_fixture::bracket(true, 0.5, Rigid3::IDENTITY)
    } else {
        sheet_perforation_fixture::bracket_at(true, 0.5, Rigid3::IDENTITY, placement)
    };
    assert!(!flat.zones.is_empty());
    let thickness = 2.0;
    let result = match folded.bead_outline(&bead, thickness, mirror) {
        Ok(outline) => json!({ "footprint": outline.footprint.map(p), "start": p(outline.start), "end": p(outline.end),
            "crownWidth": outline.crown_width, "crownLength": outline.crown_length }),
        Err(refusal) => json!({ "refusal": format!("{refusal:?}").split(' ').next().unwrap() }),
    };
    let section = bead.section;
    let observation = json!({ "panel": bead.panel, "start": p(bead.a), "end": p(bead.b), "far": bead.far,
        "section":[section.depth,section.width,section.angle,section.base_radius,section.crown_radius,section.end_length],
        "placement":[placement.cos,placement.sin,placement.shift.x,placement.shift.y],
        "thickness": thickness, "mirror": mirror, "result": result });
    println!("record\t{key}\t{observation}");
}

fn main() {
    let nominal = Bead { panel: 0, a: Vec2::new(20., 20.), b: Vec2::new(40., 35.), far: false,
        section: BeadSection { depth: 3., width: 18., angle: 0.75, base_radius: 1.2, crown_radius: 1.3, end_length: 5. } };
    let rolled = Rigid2 { cos: 0.6, sin: 0.8, shift: Vec2::new(30., -13.) };
    probe("base-identity", nominal, false, Rigid2::IDENTITY);
    probe("base-mirrored", nominal, true, Rigid2::IDENTITY);
    probe("rotated-flat", nominal, false, rolled);
    probe("rotated-mirrored-flat", nominal, true, rolled);
    let flange = Bead { panel: 1, a: Vec2::new(70., -10.), b: Vec2::new(35., -10.), far: true, ..nominal };
    probe("reversed-far-flange", flange, false, rolled);
    probe("disabled-placement", Bead { panel: 4, ..nominal }, false, rolled);
    probe("invalid-bead-before-placement", Bead { panel: 4, b: nominal.a, ..nominal }, true, rolled);
}
