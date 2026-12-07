// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures pinned spatial material-facing bead skins and their ordered creases.

use serde_json::{Value, json};
use solidcore_record::{Vec2, Vec3, develop::{Bead, BeadPart, BeadSection, FormEdge, FormFace, FormSurface, Rigid3}};

mod sheet_perforation_fixture;

fn p(point: Vec2) -> [f64; 2] { [point.x, point.y] }
fn p3(point: Vec3) -> [f64; 3] { [point.x, point.y, point.z] }

fn encode_face(face: &FormFace) -> Value {
    let part = match face.face.part {
        BeadPart::Crown => json!(["Crown", null]),
        BeadPart::Across { left, piece } => json!([if left { "Left" } else { "Right" }, piece]),
        BeadPart::Along { start, piece } => json!([if start { "StartRamp" } else { "EndRamp" }, piece]),
    };
    let surface = match face.surface {
        FormSurface::Plane => Value::Null,
        FormSurface::Extruded { a, b, mid, dir } => json!([p3(a), p3(mid), p3(b), p3(dir)]),
    };
    let edges: Vec<_> = face.edges.iter().map(|edge| match *edge {
        FormEdge::Line { a, b } => json!(["line", p3(a), p3(b)]),
        FormEdge::Arc { a, b, mid } => json!(["arc", p3(a), p3(mid), p3(b)]),
        FormEdge::Chain { ref ctrl } => json!(["chain", ctrl.iter().copied().map(p3).collect::<Vec<_>>()]),
    }).collect();
    json!({ "part": part, "top": face.face.top, "edges": edges, "surface": surface, "probe": p3(face.point), "outward": p3(face.out) })
}

fn probe(key: &str, bead: Bead, root: Rigid3) {
    let (_, folded) = sheet_perforation_fixture::bracket(true, 0.5, root);
    let thickness = 2.;
    let result = match folded.bead_form(&bead, thickness) {
        Ok(form) => json!({ "opening": form.open.map(p), "center": p(form.centre),
            "faces": form.faces.iter().map(encode_face).collect::<Vec<_>>() }),
        Err(refusal) => json!({ "refusal": format!("{refusal:?}").split(' ').next().unwrap() }),
    };
    let s = bead.section;
    let observation = json!({ "panel": bead.panel, "start": p(bead.a), "end": p(bead.b), "far": bead.far,
        "section":[s.depth,s.width,s.angle,s.base_radius,s.crown_radius,s.end_length],
        "root":[p3(root.shift),p3(root.x),p3(root.y)],"thickness": thickness,"result": result });
    println!("record\t{key}\t{observation}");
}

fn main() {
    let nominal = Bead { panel: 0, a: Vec2::new(20., 20.), b: Vec2::new(40., 35.), far: false,
        section: BeadSection { depth: 3., width: 18., angle: 0.75, base_radius: 1.2, crown_radius: 1.3, end_length: 5. } };
    let oblique = Rigid3 { x: Vec3::new(0.8, 0.6, 0.), y: Vec3::new(-0.36, 0.48, 0.8),
        z: Vec3::new(0.48, -0.64, 0.6), shift: Vec3::new(11., -12., 22.) };
    probe("near-base", nominal, Rigid3::IDENTITY);
    probe("far-flange", Bead { panel: 1, a: Vec2::new(70., -10.), b: Vec2::new(35., -10.), far: true, ..nominal }, oblique);
    probe("equal-flank-and-ramp-angle", Bead { section: BeadSection { angle: 0.6_f64.atan(), ..nominal.section }, ..nominal },
        Rigid3::IDENTITY);
    probe("asymmetric-radii-on-turned-base", Bead { section: BeadSection { base_radius: 0.6, crown_radius: 2.2, ..nominal.section },
        ..nominal }, oblique);
    probe("unplaced-form", Bead { panel: 12, ..nominal }, oblique);
    probe("invalid-form-before-placement", Bead { panel: 12, b: nominal.a, ..nominal }, oblique);
}
