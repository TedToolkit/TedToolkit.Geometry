//! Replays the SCBREP05 envelope and exact number tags from solidcore-record/src/native.rs.

use std::fmt::Write;
use solidcore::{Kernel, Vec3, primitive::api_primitives::{create_box, create_cylinder}};
use solidcore_convert::brep::to_record;
use solidcore_ops::Body;
use solidcore_record::{
    brep::{Brep, Region, Shell, VERSION, Vertex, envelope},
    native::{self, Runtime, Saved},
};
use serde_json::json;

#[path = "brep_history.rs"]
mod history;

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    history::run()?;
    let tagged = json!([null, false, true, i64::MIN, u64::MAX, 0, 0., -0., 1., f64::MAX,
        f64::from_bits(1), "路径𐐷", {"array": [3, -5.5], "text": "quote: \" and NUL: \u{0}"}]);
    let mut bytes = Vec::new();
    native::write_value(&tagged, &mut bytes)?;
    let mut remaining = bytes.as_slice();
    assert_eq!(native::read_value(&mut remaining, &mut 100)?, tagged);
    assert!(remaining.is_empty());
    println!("tagged\t{}", bytes.len());
    wire("tagged", &bytes);
    println!("tagged-json\t{}", serde_json::to_string(&tagged)?);

    let mut point = Saved {
        solid: Brep {
            version: VERSION,
            tolerance: 1e-7,
            regions: vec![Region { shells: vec![0], void: false }],
            shells: vec![Shell::Vertex { vertex: 0 }],
            faces: vec![],
            edges: vec![],
            vertices: vec![Vertex { point: [-0., -2.5, 3e5], tolerance: 1e-7 }],
        },
        metadata: metadata(),
        runtime: Runtime { size: 2.5, coarse_missing: Some((-0., u64::MAX)) },
    };
    point.metadata.color = Some([0.1, 0.5, 0.9]);
    point.metadata.boundaries = Some(vec![vec![[-0., f64::from_bits(1), 0.]]]);
    let valid = capture("point", &point)?;
    point.runtime.size = 7.;
    capture("point-resized", &point)?;

    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let mut box_body = create_box(&mut k, Vec3::ZERO, 2., 3., 4.)?;
    let solid = to_record(&mut k, &mut box_body)?.0;
    let mut body = Saved { solid, metadata: metadata(), runtime: Runtime { size: 5., coarse_missing: None } };
    let plane = envelope::Plane { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    body.metadata.face_sources = Some(std::iter::once(Some(envelope::FaceSource::PlanarShell {
        producer: Some(u64::MAX),
        source: Box::new(envelope::FaceSource::ExtrusionSide {
            segment: envelope::Segment::Conic { points: [[0., 0.], [1., 0.], [1., 1.]], middle_weight: 0.5 },
            plane: Some(plane.clone()), coalesced: false,
        }),
        inner: true, plane,
    })).chain(std::iter::repeat_with(|| None)).take(body.solid.faces.len()).collect());
    body.metadata.paint = Some(envelope::Paint { opacity: 1., faces: vec![envelope::FacePaint {
        face: 0, color: [0.1, 0.5, 0.9], opacity: 0.75,
    }] });
    body.metadata.history = Some(envelope::History {
        operands: 2,
        faces: (0..body.solid.faces.len()).map(|i| envelope::FaceHistory {
            change: envelope::Change::Modified, origins: vec![envelope::FaceOrigin::Face { operand: 0, face: i as u32 }],
        }).collect(),
        edges: (0..body.solid.edges.len()).map(|_| envelope::EdgeHistory {
            faces: vec![0],
            origins: vec![envelope::EdgeOrigin::Meeting {
                sides: [vec![envelope::FaceOrigin::Cap { end: true }], vec![envelope::FaceOrigin::Profile { segment: 0 }]],
            }],
        }).collect(),
    });
    capture("box", &body)?;

    let mut cylinder = create_cylinder(&mut k, Vec3::ZERO, 2., 3.)?;
    let solid = to_record(&mut k, &mut cylinder)?.0;
    capture("cylinder", &Saved { solid, metadata: metadata(), runtime: Runtime { size: 4., coarse_missing: None } })?;

    let mut version = valid.clone();
    version[7] = b'4';
    let mut trailing = valid.clone();
    trailing.push(0);
    let mut mutations: Vec<(&str, Vec<u8>)> = vec![
        ("version", version),
        ("truncated", valid[..valid.len()-1].to_vec()),
        ("trailing", trailing),
    ];
    let raw = serde_json::to_value(&point)?;
    for (name, path, replace) in [
        ("runtime", "/runtime/size", json!(-1.)),
        ("metadata", "/metadata/version", json!(2)),
        ("history", "/metadata/history", json!({"operands": 1, "edges": [], "faces": [{"origins": [], "change": "kept"}]})),
        ("unknown", "/runtime", json!({"size": 0., "padding": 1})),
        ("geometry-version", "/solid/version", json!(5)),
        ("large-float", "/runtime/size", json!(1e13)),
    ] {
        let mut value = raw.clone();
        *value.pointer_mut(path).expect("fixture field") = replace;
        let mut binary = native::MAGIC.to_vec();
        native::write_value(&value, &mut binary)?;
        mutations.push((name, binary));
    }
    let mut observations = Vec::new();
    for (name, bytes) in mutations {
        observations.push(u8::from(native::decode(&bytes).is_err()));
        wire(name, &bytes);
    }
    print!("invalid");
    for v in observations {
        print!("\t{v}");
    }
    println!();
    Ok(())
}

fn metadata() -> envelope::Metadata {
    envelope::Metadata {
        version: envelope::VERSION, color: None, paint: None, boundaries: None, face_sources: None, history: None,
        preserve_boundaries: true,
    }
}

fn capture(name: &str, saved: &Saved) -> Result<Vec<u8>, Box<dyn std::error::Error>> {
    let bytes = native::encode(saved)?;
    let decoded = native::decode(&bytes)?;
    let geometry = decoded.solid;
    let volume = if geometry.faces.is_empty() { 0. } else { Body::from_record(&geometry, true)?.0.volume(1e-7)? };
    println!("{name}\t{}\t{}\t{}\t{}\t{}\t{volume:.17e}", bytes.len(), geometry.faces.len(), geometry.edges.len(),
        geometry.vertices.len(), decoded.runtime.size);
    wire(name, &bytes);
    Ok(bytes)
}

fn wire(name: &str, bytes: &[u8]) {
    let mut hex = String::with_capacity(bytes.len() * 2);
    for value in bytes {
        write!(&mut hex, "{value:02x}").unwrap();
    }
    println!("{name}-wire\t\"{hex}\"");
}
