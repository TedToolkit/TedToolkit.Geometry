// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures exact weld section geometry, open sagitta bounds and intermittent spans.

use serde_json::{Value, json};
use solidcore::geom::vector3d::{Point3, Vec3};
use solidcore::surface::procedural_blend::{
    bead::{BeadArc, BeadDefinition, BeadSpan, equal_legs_for_throat},
    chamfer::{ChamferDefinition, ChamferSize},
};

fn p(point: Point3) -> [f64; 3] { [point.x, point.y, point.z] }
fn v(vector: Vec3) -> [f64; 3] { [vector.x, vector.y, vector.z] }

fn section(key: &str, size: ChamferSize, inputs: &[f64], wedge: f64, sagitta: f64) {
    let result = match ChamferDefinition::new(size, wedge) {
        Err(_) => json!({ "refusal": "Rails" }),
        Ok(rails) => match BeadDefinition::new(rails, sagitta) {
            Ok(bead) => {
                let throat = bead.throat();
                json!({ "chord": bead.chord(), "toes": bead.toe_angles(), "concaveLimit": bead.bound(-1.),
                    "convexLimit": bead.bound(1.), "overhang": bead.overhang_bound(), "throat": throat,
                    "area": bead.section_area(), "equalLeg": equal_legs_for_throat(throat, wedge, sagitta) })
            }
            Err(_) if !sagitta.is_finite() => json!({ "refusal": "Sagitta" }),
            Err(_) => {
                let limit = (BeadDefinition { chamfer: rails, sagitta }).check().unwrap_err().bound;
                let suggested = if limit > 0. { f64::from_bits(limit.to_bits() - 1) } else { 0. };
                let retry = BeadDefinition::new(rails, sagitta.signum() * suggested).is_ok();
                json!({ "refusal": "FaceContact", "limit": limit, "suggested": suggested, "retry": retry })
            }
        },
    };
    let kind = match size { ChamferSize::Distances(_) => "setbacks", ChamferSize::DistanceAngle { .. } => "angle",
        ChamferSize::Chord(_) => "chord" };
    let observation = json!({ "kind": kind, "inputs": inputs, "wedge": wedge, "sagitta": sagitta, "result": result });
    println!("record\t{key}\t{observation}");
}

fn arc(key: &str, first: Point3, second: Point3, along: Vec3, convex: Vec3, sagitta: f64) {
    let result = BeadArc::new(first, second, along, convex, sagitta).ok().map(|arc| {
        let (row, weights) = arc.rows();
        json!({ "center": p(arc.centre), "radius": arc.radius, "turn": arc.turn, "x": v(arc.x), "y": v(arc.y),
            "controls": row.map(p), "weights": weights,
            "middleTangent": v(arc.tangent(arc.turn / 2.)) })
    });
    let observation = json!({ "first": p(first), "second": p(second), "along": v(along), "outward": v(convex),
        "sagitta": sagitta, "result": result });
    println!("record\t{key}\t{observation}");
}

fn spans(key: &str, input: &[(f64, f64)]) {
    let result = BeadSpan::along(input).ok().map(|spans| spans.iter().map(|span| [span.from, span.to, span.share()]).collect::<Vec<_>>());
    let observation: Value = json!({ "spans": input, "result": result });
    println!("record\t{key}\t{observation}");
}

fn main() {
    let right = std::f64::consts::FRAC_PI_2;
    let legs = ChamferSize::Distances([4., 4.]);
    section("flat-equal-legs", legs, &[4., 4.], right, 0.);
    section("convex-equal-legs", legs, &[4., 4.], right, 2.);
    section("concave-equal-legs", legs, &[4., 4.], right, -0.8);
    section("convex-overhang", legs, &[4., 4.], right, 3.4);
    section("convex-limit-refusal", legs, &[4., 4.], right, 9.);
    section("concave-limit-refusal", legs, &[4., 4.], right, -3.);
    section("obtuse-toe", ChamferSize::Distances([2., 8.]), &[2., 8.], 0.5, -0.10);
    section("obtuse-toe-refusal", ChamferSize::Distances([2., 8.]), &[2., 8.], 0.5, -0.25);
    section("shallow-signed-sagitta", legs, &[4., 4.], right, -1e-7);
    section("chord-size", ChamferSize::Chord(5.), &[5.], 1.15, 0.3);
    section("angular-rail-size", ChamferSize::DistanceAngle {distance: 3., angle: 0.48}, &[3., 0.48], 1.2, -0.3);
    section("invalid-wedge", legs, &[4., 4.], 0., 0.);
    section("nonfinite-sagitta", legs, &[4., 4.], right, f64::NAN);

    let first = Point3::new(3., 2., 7.);
    let second = Point3::new(7., 2., 7.);
    let along = Vec3::new(0., 0., 3.);
    let outward = Vec3::new(4., 1., 2.);
    arc("arc-convex", first, second, along, outward, 0.85);
    arc("arc-concave", first, second, along, outward, -0.85);
    arc("arc-convex-major", first, second, along, outward, 3.1);
    arc("arc-oblique", Point3::new(30., -47., 9.), Point3::new(33., -43., 9.), along, Vec3::new(-4., 3., 7.), -0.6);
    arc("arc-zero-sagitta", first, second, along, outward, 0.);
    arc("arc-zero-chord", first, first, along, outward, 0.5);
    arc("arc-outward-along-chord", first, second, along, Vec3::new(2., 0., 0.), 0.5);
    arc("arc-invalid-normal", first, second, Vec3::new(0., 0., 0.), outward, 0.5);

    spans("whole-span", &[(0., 1.)]);
    spans("merge-touching-spans", &[(0., 0.3), (0.3, 0.45), (0.5, 0.6), (0.6, 0.9)]);
    spans("keep-near-but-separated-spans", &[(0., 0.3), (0.3000000000000001, 0.5)]);
    spans("refuse-overlap", &[(0., 0.3), (0.25, 0.9)]);
    spans("refuse-reversal", &[(0.9, 0.5)]);
    spans("refuse-nonfinite", &[(0., f64::NAN)]);
    spans("refuse-empty", &[]);
}
