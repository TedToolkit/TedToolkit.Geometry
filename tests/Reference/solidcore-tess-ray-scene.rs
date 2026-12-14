// Rust reference probe for solidcore-tess/src/ray.rs. Use this as a temporary binary
// with the pinned solidcore-tess and solidcore-record path dependencies plus flate2 and serde_json.
use flate2::read::GzDecoder;
use solidcore_record::brep::Brep;
use serde_json::{Value, json};
use solidcore_tess::ray::{Front, FrontError, Scene};
use std::{fs::File, path::Path};

fn fixture(root: &Path, name: &str) -> Brep {
    let input = File::open(root.join(format!("{name}.json.gz"))).unwrap();
    serde_json::from_reader(GzDecoder::new(input)).unwrap()
}

fn main() {
    let folder = std::env::args_os().nth(1).unwrap();
    let body = fixture(Path::new(&folder), "box_2x3x4");
    let placed = fixture(Path::new(&folder), "box_2x3x4_placed");
    let owner = |body: &Brep| (0..body.faces.len()).map(Some).collect::<Vec<_>>();
    let body_owners = owner(&body);
    let placed_owners = owner(&placed);
    let foreign = vec![None; body.faces.len()];
    let local_origin = [-2.0, 1.0, 2.0];
    let local_dir = [2.0, 0.0, 0.0];
    let both_origin = [-14.0, 5.141172093548649, -6.4960109054255135];
    let both_dir = [15.0, -3.641172093548649, 8.496010905425514];
    let local = [0.0, 4.0];
    let multiple = [&body];
    let rear = [&placed];
    let cases = [
        ("interior", &body, body_owners.as_slice(), [].as_slice(), local_origin, local_dir, local),
        ("finite-clip-miss", &body, body_owners.as_slice(), [].as_slice(), local_origin, local_dir, [0.0, 0.75]),
        ("finite-clip-exit", &body, body_owners.as_slice(), [].as_slice(), local_origin, local_dir, [1.2, 3.0]),
        ("foreign", &body, foreign.as_slice(), [].as_slice(), local_origin, local_dir, local),
        ("context-tie", &body, body_owners.as_slice(), multiple.as_slice(), local_origin, local_dir, local),
        ("context-before", &placed, placed_owners.as_slice(), multiple.as_slice(), both_origin, both_dir, local),
        ("context-behind", &body, body_owners.as_slice(), rear.as_slice(), both_origin, both_dir, local),
    ];
    for (name, edited, owners, context, origin, direction, range) in cases {
        let scene = prepared(name, edited, owners, context, 8_000_000).unwrap();
        query(name, "cold", &scene, origin, direction, range, 8_000_000);
        query(name, "warm", &scene, origin, direction, range, 8_000_000);
        query(name, "warm-zero", &scene, origin, direction, range, 0);
    }

    let scene = prepared("invalid-query-scene", &body, &body_owners, &[], 8_000_000).unwrap();
    for (name, origin, direction, range) in [
        ("reversed-depth", local_origin, local_dir, [4.0, 0.0]),
        ("equal-depth", local_origin, local_dir, [4.0, 4.0]),
        ("negative-lower", local_origin, local_dir, [-0.25, 4.0]),
        ("zero-direction", local_origin, [-0.0, 0.0, -0.0], local),
        ("nonfinite-origin", [f64::NAN, 1.0, 2.0], local_dir, local),
        ("nonfinite-direction", local_origin, [2.0, f64::INFINITY, 0.0], local),
        ("nonfinite-upper", local_origin, local_dir, [0.0, f64::INFINITY]),
        ("nonfinite-lower", local_origin, local_dir, [f64::NAN, 4.0]),
    ] {
        query(name, "invalid", &scene, origin, direction, range, 123);
    }

    let mut empty = body.clone();
    empty.faces.clear();
    empty.shells.clear();
    empty.regions.clear();
    empty.edges.clear();
    empty.vertices.clear();
    let scene = prepared("empty-scene", &empty, &[], &[], 123).unwrap();
    for (name, direction, range) in [
        ("empty", local_dir, local),
        ("empty-nonzero-subnormal-direction", [f64::from_bits(1), -0.0, 0.0], local),
        ("empty-signed-zero-lower", local_dir, [-0.0, 4.0]),
    ] {
        query(name, "empty", &scene, local_origin, direction, range, 123);
    }

    let face_cap = fixture(Path::new(&folder), "rig_tapered_text_cut_over_block_edge");
    let short = &body_owners[..body_owners.len() - 1];
    for (name, owners, contexts) in [
        ("owner-count", short, [].as_slice()),
        ("owner-count-before-context-cap", short, [&body; 65].as_slice()),
        ("context-cap", body_owners.as_slice(), [&body; 65].as_slice()),
        ("face-cap", body_owners.as_slice(), [&face_cap; 18].as_slice()),
    ] {
        assert!(prepared(name, &body, owners, contexts, 123).is_err());
    }
}

fn prepared<'a>(
    name: &str,
    edited: &'a Brep,
    owners: &[Option<usize>],
    context: &[&'a Brep],
    initial: usize,
) -> Result<Scene<&'a Brep, usize>, FrontError> {
    let mut remaining = initial;
    let result = Scene::prepare(edited, owners, context, &mut remaining);
    let outcome = match result {
        Ok(_) => json!({ "kind": "Prepared" }),
        Err(error) => capture_error(error),
    };
    println!("{}", json!({ "case": name, "phase": "prepare", "initial": initial,
        "remaining": remaining, "outcome": outcome }));
    result
}

fn query(
    name: &str, phase: &str, scene: &Scene<&Brep, usize>,
    origin: [f64; 3], direction: [f64; 3], range: [f64; 2], initial: usize,
) {
    let mut remaining = initial;
    let outcome = match scene.front(origin, direction, range, &mut remaining) {
        Ok(Front::Miss) => json!({ "kind": "Miss" }),
        Ok(Front::Unresolved) => json!({ "kind": "Unresolved" }),
        Ok(Front::Hit { owner, depth }) => capture_depth("Hit", Some(owner), depth),
        Ok(Front::Foreign { depth }) => capture_depth("Foreign", None, depth),
        Ok(Front::Occluded { depth }) => capture_depth("Occluded", None, depth),
        Err(error) => capture_error(error),
    };
    println!("{}", json!({ "case": name, "phase": phase, "initial": initial,
        "remaining": remaining, "depth_bits": range.map(f64::to_bits), "outcome": outcome }));
}

fn capture_error(error: FrontError) -> Value {
    match error {
        FrontError::InvalidRay => json!({ "kind": "InvalidRay" }),
        FrontError::InvalidOwnerMap => json!({ "kind": "InvalidOwnerMap" }),
        FrontError::GeometryBudget => json!({ "kind": "GeometryBudget" }),
        FrontError::Proof(proof) => json!({ "kind": "Proof", "proof": format!("{proof:?}") }),
    }
}

fn capture_depth(kind: &str, owner: Option<usize>, depth: [f64; 2]) -> Value {
    json!({ "kind": kind, "owner": owner, "depth": depth, "bits": depth.map(f64::to_bits) })
}
