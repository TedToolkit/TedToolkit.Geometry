// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the fixed develop/fold/perforation chain with controlled placement cases.

use serde_json::json;
use solidcore_ops::develop::{HoleBend, hole_masses, zone_middle};
use solidcore_record::{Loop2, Region2, Vec2, Vec3, develop::{HolePanel, Rigid3}};

mod sheet_perforation_fixture;

fn p(point: Vec2) -> [f64; 2] { [point.x, point.y] }
fn p3(point: Vec3) -> [f64; 3] { [point.x, point.y, point.z] }

fn probe(key: &str, toward: bool, k: f64, root: Rigid3, mode: &str) {
    let (flat, folded) = sheet_perforation_fixture::bracket(toward, k, root);
    let zone = flat.zones[0].clone();
    let bend = HoleBend { zone: zone.clone(), bent: folded.bends[0].unwrap(), tabs: vec![] };
    let center = zone_middle(&zone);
    let [a, b] = [zone.near[0], zone.far[0]];
    let [dx, dy] = [a.x - b.x, a.y - b.y];
    let width = dx.hypot(dy);
    let beside = Vec2::new(center.x + 12. * dx / width, center.y + 12. * dy / width);
    let end = Vec2::new((a.x + b.x) / 2., (a.y + b.y) / 2.);
    let mut bends = vec![bend.clone()];
    let mut material: Vec<_> = flat.panels.iter().enumerate().filter_map(|(i, panel)| {
        panel.as_ref().map(|panel| (i, panel.region.clone()))
    }).collect();
    let panels: Vec<_> = (0..flat.panels.len()).map(|i| HolePanel {
        planar: true, place: folded.places[i].zip(flat.placements[i]),
    }).collect();
    let mut thickness = 2.;
    let holes = match mode {
        "inside-and-across" => vec![(center, 0.4 * width), (center, 2. * width), (beside, 2.)],
        "from-panel" => vec![(Vec2::new(center.x + 0.8 * dx, center.y + 0.8 * dy), 0.4 * width)],
        "end" => vec![(end, 1.)],
        "outside" => vec![(Vec2::new(500., 500.), 1.)],
        "missing-panel" => {
            material[0].0 = panels.len();
            vec![(beside, 1.)]
        }
        "tab" => {
            bends[0].tabs.push((Region2 { outer: Loop2::circle(center, 0.75), holes: vec![] }, 1));
            vec![(center, 0.3)]
        }
        "two-bends" => {
            bends.push(bend);
            vec![(center, 0.3)]
        }
        "invalid-thickness" => {
            thickness = -1.;
            vec![(center, 0.3)]
        }
        "invalid-hole" => vec![(center, 0.)],
        _ => unreachable!(),
    };
    let result = match hole_masses(&panels, &material, &bends, &holes, thickness) {
        Ok(masses) => json!({ "masses": masses.iter().map(|mass| json!({
            "volume": mass.volume, "area": mass.area, "centroid": p3(mass.centroid), "inertia": mass.inertia,
        })).collect::<Vec<_>>() }),
        Err(refusal) => json!({ "refusal": format!("{refusal:?}") }),
    };
    let observation = json!({ "toward": toward, "k": k, "origin": p3(root.shift), "x": p3(root.x), "y": p3(root.y),
        "thickness": thickness, "mode": mode, "center": p(center),
        "holes": holes.iter().map(|&(at, radius)| json!([p(at), radius])).collect::<Vec<_>>(), "result": result });
    println!("record\t{key}\t{observation}");
}

fn main() {
    let identity = Rigid3::IDENTITY;
    let oblique = Rigid3 { x: Vec3::new(0.8, 0.6, 0.), y: Vec3::new(-0.36, 0.48, 0.8),
        z: Vec3::new(0.48, -0.64, 0.6), shift: Vec3::new(1000., 2000., -4000.) };
    probe("toward-three-parts", true, 0.5, identity, "inside-and-across");
    probe("away-three-parts", false, 0.5, identity, "inside-and-across");
    probe("off-center-neutral-and-oblique", true, 0.32, oblique, "inside-and-across");
    probe("hole-center-on-panel", false, 0.7, oblique, "from-panel");
    probe("across-bend-end", true, 0.5, identity, "end");
    probe("outside-material", true, 0.5, identity, "outside");
    probe("missing-panel-index", true, 0.5, identity, "missing-panel");
    probe("tab-rides-with-panel", true, 0.5, identity, "tab");
    probe("two-bend-refusal", true, 0.5, identity, "two-bends");
    probe("invalid-thickness-folded", true, 0.5, identity, "invalid-thickness");
    probe("invalid-hole-folded", true, 0.5, identity, "invalid-hole");
}
