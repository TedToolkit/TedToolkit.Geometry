// Reference probe for the native first-material ray scene at the fixed SolidCore pin.

use flate2::read::GzDecoder;
use serde_json::{Value, json};
use solidcore_record::brep::{Brep, Surface};
use solidcore_tess::ray::{Front, FrontError, Scene};
use std::{fs::File, path::Path};

const WORK: usize = 8_000_000;
const DIRECTION: [f64; 3] = [-2.0, 0.0, 0.0];
const RANGE: [f64; 2] = [0.0, 8.0];

fn main() {
    let fixture = std::env::args_os().nth(1).expect("expected the pinned gzip fixture path");
    let input = File::open(Path::new(&fixture)).expect("could not open cylinder fixture");
    let body: Brep = serde_json::from_reader(GzDecoder::new(input)).expect("invalid cylinder JSON");
    body.validate().expect("cylinder fixture must pass native validation");
    assert_eq!((body.faces.len(), body.edges.len(), body.vertices.len()), (3, 3, 2));
    assert!(matches!(
        body.faces[0].parameters(),
        Surface::RationalSpline { homogeneous, .. }
            if homogeneous.len() == 9 && homogeneous.iter().all(|row| row.len() == 2)
    ));

    let owners = [Some(0_i32), None, None];
    for (case, origin) in [
        ("wall-interior", [16.0, 8.0, 2.5]),
        ("outside-world-slab", [16.0, 20.0, 2.5]),
    ] {
        let mut remaining = WORK;
        let prepared = Scene::prepare(&body, &owners, &[], &mut remaining);
        let outcome = match &prepared {
            Ok(_) => json!({ "kind": "Prepared" }),
            Err(error) => error_outcome(*error),
        };
        emit(case, "prepare", origin, WORK, remaining, outcome);
        let Ok(scene) = prepared else { continue };

        for (phase, initial) in [("cold", WORK), ("warm", WORK), ("warm-zero", 0)] {
            let mut remaining = initial;
            let outcome = match scene.front(origin, DIRECTION, RANGE, &mut remaining) {
                Ok(Front::Miss) => json!({ "kind": "Miss" }),
                Ok(Front::Unresolved) => json!({ "kind": "Unresolved" }),
                Ok(Front::Hit { owner, depth }) => depth_outcome("Hit", Some(owner), depth),
                Ok(Front::Foreign { depth }) => depth_outcome("Foreign", None, depth),
                Ok(Front::Occluded { depth }) => depth_outcome("Occluded", None, depth),
                Err(error) => error_outcome(error),
            };
            emit(case, phase, origin, initial, remaining, outcome);
        }
    }
}

fn error_outcome(error: FrontError) -> Value {
    match error {
        FrontError::InvalidRay => json!({ "kind": "InvalidRay" }),
        FrontError::InvalidOwnerMap => json!({ "kind": "InvalidOwnerMap" }),
        FrontError::GeometryBudget => json!({ "kind": "GeometryBudget" }),
        FrontError::Proof(proof) => json!({ "kind": "Proof", "proof": format!("{proof:?}") }),
    }
}

fn depth_outcome(kind: &str, owner: Option<i32>, depth: [f64; 2]) -> Value {
    json!({ "kind": kind, "owner": owner, "depth": depth, "bits": depth.map(bits) })
}

fn emit(case: &str, phase: &str, origin: [f64; 3], initial: usize, remaining: usize, outcome: Value) {
    println!("{}", json!({
        "case": case, "phase": phase, "owners": [Some(0_i32), None::<i32>, None::<i32>], "context_count": 0,
        "origin": origin, "origin_bits": origin.map(bits), "direction": DIRECTION,
        "direction_bits": DIRECTION.map(bits), "range": RANGE, "range_bits": RANGE.map(bits),
        "initial": initial, "remaining": remaining, "outcome": outcome,
    }));
}

fn bits(value: f64) -> String {
    format!("{:016X}", value.to_bits())
}
