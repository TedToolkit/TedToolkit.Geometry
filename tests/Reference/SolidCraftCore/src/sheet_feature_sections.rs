// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures pinned sheet bead sections and planar perforation properties.

use serde_json::{Value, json};
use solidcore_ops::develop::{BeadRefusal, bead_flank_angle, bead_footprint, flat_hole_masses};
use solidcore_record::{Vec2, Vec3, develop::{Bead, BeadSection, Rigid3}};

fn v(x: f64, y: f64) -> Vec2 { Vec2::new(x, y) }
fn vec3(x: f64, y: f64, z: f64) -> Vec3 { Vec3::new(x, y, z) }
fn p(point: Vec2) -> [f64; 2] { [point.x, point.y] }
fn p3(point: Vec3) -> [f64; 3] { [point.x, point.y, point.z] }

fn perforations(key: &str, frame: Rigid3, holes: &[(Vec2, f64)], thickness: f64) {
    let result = match flat_hole_masses(&frame, holes, thickness) {
        Ok(masses) => json!({ "masses": masses.iter().map(|mass| json!({
            "volume": mass.volume, "area": mass.area, "centroid": p3(mass.centroid), "inertia": mass.inertia,
        })).collect::<Vec<_>>() }),
        Err(refusal) => json!({ "refusal": format!("{refusal:?}") }),
    };
    let observation = json!({ "origin": p3(frame.shift), "x": p3(frame.x), "y": p3(frame.y), "thickness": thickness,
        "holes": holes.iter().map(|&(point, radius)| json!([p(point), radius])).collect::<Vec<_>>(),
        "result": result });
    println!("record\t{key}\t{observation}");
}

fn bead_failure(failure: BeadRefusal) -> Value {
    match failure {
        BeadRefusal::Angle { angle } => json!({ "refusal": "Angle", "angle": angle }),
        BeadRefusal::GentleBend { rise } => json!({ "refusal": "GentleBend", "rise": rise }),
        BeadRefusal::ShallowFlanks { angle, min_depth } =>
            json!({ "refusal": "ShallowFlanks", "angle": angle, "limit": min_depth }),
        BeadRefusal::ShallowRamps { angle } => json!({ "refusal": "ShallowRamps", "angle": angle }),
        BeadRefusal::NoCrown { angle, min_width } => json!({ "refusal": "NoCrown", "angle": angle, "limit": min_width }),
        BeadRefusal::TooShort { min_length, .. } => json!({ "refusal": "TooShort", "limit": min_length }),
        BeadRefusal::CrownWidth { .. } => json!({ "refusal": "CrownWidth" }),
        other => json!({ "refusal": format!("{other:?}") }),
    }
}

fn bead(key: &str, bead: Bead, thickness: f64) {
    let result = match bead_footprint(&bead, thickness) {
        Ok(corners) => json!({ "corners": corners.map(p) }),
        Err(failure) => bead_failure(failure),
    };
    let BeadSection { depth, width, angle, base_radius, crown_radius, end_length } = bead.section;
    let observation = json!({ "panel": bead.panel, "start": p(bead.a), "end": p(bead.b), "far": bead.far,
        "section": [depth, width, angle, base_radius, crown_radius, end_length], "thickness": thickness, "result": result });
    println!("record\t{key}\t{observation}");
}

fn flank(key: &str, depth: f64, width: f64, crown: f64) {
    let result = match bead_flank_angle(depth, width, crown) {
        Ok(angle) => json!({ "angle": angle }),
        Err(failure) => bead_failure(failure),
    };
    let observation = json!({ "depth": depth, "width": width, "crown": crown, "result": result });
    println!("record\t{key}\t{observation}");
}

fn main() {
    let world = Rigid3::IDENTITY;
    let oblique = Rigid3 {
        x: vec3(0.8, 0.6, 0.), y: vec3(-0.36, 0.48, 0.8), z: vec3(0.48, -0.64, 0.6),
        shift: vec3(19., -14., 27.),
    };
    perforations("world-flat", world, &[(v(3., -5.), 1.4)], 2.0);
    perforations("tilted-flat", oblique, &[(v(-2., 5.), 0.25), (v(1.4, -0.8), 4.2)], 0.8);
    perforations("area-neutral", oblique, &[(v(-0.4, 3.), 7.)], 7.);
    perforations("empty", world, &[], 1.);
    perforations("zero-thickness", world, &[], 0.);
    perforations("nonfinite-thickness", world, &[(v(0., 0.), 1.)], f64::NAN);
    perforations("invalid-second-hole", world, &[(v(0., 0.), 0.7), (v(-1., 2.), 0.)], 4.);
    perforations("nonfinite-center", world, &[(v(f64::NAN, 0.), 1.)], 2.);

    let section = BeadSection { depth: 3., width: 18., angle: 0.7, base_radius: 1.2, crown_radius: 1.3, end_length: 5. };
    let nominal = Bead { panel: 2, a: v(-3., 6.), b: v(13., 18.), far: false, section };
    bead("oblique-bead", nominal, 1.);
    bead("reversed-far-bead", Bead { a: nominal.b, b: nominal.a, far: true, ..nominal }, 1.);
    bead("invalid-bead-thickness", nominal, 0.);
    bead("degenerate-centerline", Bead { b: nominal.a, ..nominal }, 1.);
    bead("negative-depth", Bead { section: BeadSection { depth: -1., ..section }, ..nominal }, 1.);
    bead("angle-limit", Bead { section: BeadSection { angle: 1e-3, ..section }, ..nominal }, 1.);
    bead("radius-limit", Bead { section: BeadSection { base_radius: 0.0005, ..section }, ..nominal }, 1.);
    bead("gentle-bend", Bead { section: BeadSection { angle: 0.0011, ..section }, ..nominal }, 1.);
    bead("shallow-flanks", Bead { section: BeadSection { depth: 0.7, ..section }, ..nominal }, 1.);
    bead("shallow-ramps", Bead { section: BeadSection { depth: 1., angle: 0.4, end_length: 0.05, ..section }, ..nominal }, 1.);
    bead("missing-crown", Bead { section: BeadSection { width: 4., ..section }, ..nominal }, 1.);
    bead("short-centerline", Bead { b: v(2., 6.), ..nominal }, 1.);

    flank("specified-crown", 5., 16., 6.);
    flank("zero-crown", 2., 15., 0.);
    flank("signed-rise", -2., 15., 5.);
    flank("crown-equals-width", 2., 12., 12.);
    flank("crown-below-zero", 2., 12., -0.125);
    flank("nonfinite-depth", f64::NAN, 12., 1.);
}
