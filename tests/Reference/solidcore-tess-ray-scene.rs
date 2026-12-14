// Rust reference probe for solidcore-tess/src/ray.rs. Use this as a temporary binary
// with the pinned solidcore-tess and solidcore-record path dependencies plus flate2 and serde_json.
use flate2::read::GzDecoder;
use solidcore_record::brep::Brep;
use serde_json::{Value, json};
use solidcore_tess::ray::{Front, FrontError, ProofError, Scene};
use std::{collections::BTreeSet, fs::File, path::Path};

fn fixture(root: &Path, name: &str) -> Brep {
    let input = File::open(root.join(format!("{name}.json.gz"))).unwrap();
    serde_json::from_reader(GzDecoder::new(input)).unwrap()
}

fn main() {
    let mut capture = Capture::default();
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
    let mut warmed_interior = None;
    for (name, edited, owners, context, origin, direction, range) in cases {
        let scene = capture.prepare(name, edited, owners, context, 8_000_000).unwrap();
        let _ = capture.query(name, "cold", &scene, origin, direction, range, 8_000_000);
        let warm = capture.query(name, "warm", &scene, origin, direction, range, 8_000_000);
        let _ = capture.query(name, "warm-zero", &scene, origin, direction, range, 0);
        if name == "interior" {
            assert!(matches!(warm.0, Ok(Front::Hit { owner: 2, .. })));
            warmed_interior = Some(scene);
        }
    }

    let scene = capture.prepare("invalid-query-scene", &body, &body_owners, &[], 8_000_000).unwrap();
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
        let _ = capture.query(name, "invalid", &scene, origin, direction, range, 123);
    }

    let mut empty = body.clone();
    empty.faces.clear();
    empty.shells.clear();
    empty.regions.clear();
    empty.edges.clear();
    empty.vertices.clear();
    let scene = capture.prepare("empty-scene", &empty, &[], &[], 123).unwrap();
    for (name, direction, range) in [
        ("empty", local_dir, local),
        ("empty-nonzero-subnormal-direction", [f64::from_bits(1), -0.0, 0.0], local),
        ("empty-signed-zero-lower", local_dir, [-0.0, 4.0]),
    ] {
        let _ = capture.query(name, "empty", &scene, local_origin, direction, range, 123);
    }

    let face_cap = fixture(Path::new(&folder), "rig_tapered_text_cut_over_block_edge");
    let short = &body_owners[..body_owners.len() - 1];
    for (name, owners, contexts) in [
        ("owner-count", short, [].as_slice()),
        ("owner-count-before-context-cap", short, [&body; 65].as_slice()),
        ("context-cap", body_owners.as_slice(), [&body; 65].as_slice()),
        ("face-cap", body_owners.as_slice(), [&face_cap; 18].as_slice()),
    ] {
        assert!(capture.prepare(name, &body, owners, contexts, 123).is_err());
    }
    assert_eq!(capture.keys.len(), 45, "the original observations must come first");

    capture_extra(&mut capture, &body, &body_owners, &warmed_interior.unwrap(), local_origin, local_dir, local);
}

fn capture_extra(
    capture: &mut Capture,
    body: &Brep,
    owners: &[Option<usize>],
    warm: &Scene<&Brep, usize>,
    origin: [f64; 3],
    direction: [f64; 3],
    range: [f64; 2],
) {
    let cold = capture.prepare("interior-cold-150-scene", body, owners, &[], 8_000_000).unwrap();
    let first = capture.query("interior", "cold-150", &cold, origin, direction, range, 150);
    let replay = capture.query("interior", "warm-150", warm, origin, direction, range, 150);
    assert_eq!(first.0, Err(FrontError::Proof(ProofError::WorkExhausted)));
    assert_eq!(first, replay, "short work must stop at the same debit when warm");

    let box_boundary = capture.prepare("box-affine-boundary-scene", body, owners, &[], 8_000_000).unwrap();
    for (name, origin, direction, range) in [
        ("clip-exact-lower", origin, direction, [1.0, 1.75]),
        ("clip-exact-upper", origin, direction, [0.0, 1.0]),
        ("coplanar-interior", [0.0, 1.0, 2.0], [0.0, 1.0, 0.0], [0.25, 1.75]),
    ] {
        let (answer, _) = capture.query(name, "boundary", &box_boundary, origin, direction, range, 8_000_000);
        assert_eq!(answer, Ok(Front::Unresolved), "{name}");
    }

    // The original top face has an oversized plane chart, so y=0 lies inside
    // its chart on the authored trim. Isolate it from the adjacent side face.
    let mut top = body.clone();
    top.faces.truncate(1);
    top.shells.clear();
    top.regions.clear();
    let top = capture.prepare("box-top-trim-scene", &top, &[Some(0)], &[], 8_000_000).unwrap();
    for (name, y) in [
        ("top-trim-boundary", 0.0),
        ("top-trim-interior", 0.125),
        ("top-trim-exterior", -0.125),
    ] {
        let (answer, _) = capture.query(name, "boundary", &top, [1.0, y, 6.0], [0.0, 0.0, -2.0], [0.0, 1.75], 8_000_000);
        if y > 0.0 {
            let Ok(Front::Hit { owner: 0, depth: [low, high] }) = answer else {
                panic!("{name}: expected owned hit, got {answer:?}");
            };
            assert!(low <= 1.0 && 1.0 <= high, "{name}: depth excludes 1");
        } else {
            let expected = if y == 0.0 { Front::Unresolved } else { Front::Miss };
            assert_eq!(answer, Ok(expected), "{name}");
        }
    }
}

#[derive(Default)]
struct Capture {
    keys: BTreeSet<(&'static str, &'static str)>,
}

impl Capture {
    fn prepare<'a>(
        &mut self,
        name: &'static str,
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
        self.emit(name, "prepare", json!({ "case": name, "phase": "prepare", "initial": initial,
            "remaining": remaining, "outcome": outcome }));
        result
    }

    fn query(
        &mut self,
        name: &'static str, phase: &'static str, scene: &Scene<&Brep, usize>,
        origin: [f64; 3], direction: [f64; 3], range: [f64; 2], initial: usize,
    ) -> (Result<Front<usize>, FrontError>, usize) {
        let mut remaining = initial;
        let result = scene.front(origin, direction, range, &mut remaining);
        let outcome = match result {
            Ok(Front::Miss) => json!({ "kind": "Miss" }),
            Ok(Front::Unresolved) => json!({ "kind": "Unresolved" }),
            Ok(Front::Hit { owner, depth }) => capture_depth("Hit", Some(owner), depth),
            Ok(Front::Foreign { depth }) => capture_depth("Foreign", None, depth),
            Ok(Front::Occluded { depth }) => capture_depth("Occluded", None, depth),
            Err(error) => capture_error(error),
        };
        self.emit(name, phase, json!({ "case": name, "phase": phase, "initial": initial,
            "remaining": remaining, "depth_bits": range.map(f64::to_bits), "outcome": outcome }));
        (result, remaining)
    }

    fn emit(&mut self, name: &'static str, phase: &'static str, row: Value) {
        assert!(self.keys.insert((name, phase)), "duplicate observation: {name}/{phase}");
        println!("{row}");
    }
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
