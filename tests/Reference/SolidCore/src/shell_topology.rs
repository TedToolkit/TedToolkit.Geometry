use solidcore::{Kernel, mass::integrator::properties::{brep_area, brep_volume_default}};
use solidcore_convert::brep::to_kernel_body;
use solidcore_record::{
    brep::{Brep, Curve, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace, Region, Shell, Surface, VERSION, Vertex, envelope},
    native::{Runtime, Saved, decode, encode},
};
use solidcore_tess::{MeshTolerance, plan};
use std::{collections::BTreeMap, error::Error};

const TETRA: [[f64; 3]; 4] = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
const FACES: [[usize; 3]; 4] = [[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]];

pub fn run() -> Result<(), Box<dyn Error>> {
    // The tetra and hollow rows in solidcore-record/src/brep/tests.rs, with orthogonal face charts.
    let solid = tetra(false);
    let hollow = tetra(true);
    for (name, record) in [("closed", &solid), ("void", &hollow)] {
        let saved = Saved {
            solid: record.clone(),
            runtime: Runtime { size: 0.0, coarse_missing: None },
            metadata: envelope::Metadata {
                version: envelope::VERSION, color: None, paint: None, boundaries: None,
                face_sources: None, history: None, preserve_boundaries: false,
            },
        };
        let round_trip = decode(&encode(&saved)?)?.solid == *record;
        let mut kernel = Kernel::default();
        let mut body = to_kernel_body(&mut kernel, record, true)?;
        let area = brep_area(&kernel, &mut body, 1e-7).map_err(|e| format!("area: {e:?}"))?;
        let volume = brep_volume_default(&kernel, &mut body, 1e-7).map_err(|e| format!("volume: {e:?}"))?;
        println!("{name}-body\t{}\t{}\t{}\t{}\t{}\t{}\t{area:.17}\t{volume:.17}",
            record.vertices.len(), record.edges.len(), record.faces.len(), record.shells.len(),
            record.regions.len(), u8::from(round_trip));
        let (planned, stats) = plan(record, &MeshTolerance::chord(0.001), 2.0)?;
        let (mesh, refused) = planned.welded()?;
        if !stats.unmeshed.is_empty() || !refused.is_empty() {
            return Err(format!("Unmeshed {name} topology: {:?}, {refused:?}", stats.unmeshed).into());
        }
        super::measure_mesh(&format!("{name}-mesh"), &mesh);
    }

    let uv = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    let plane = Surface::Plane { origin: [0.0; 3], u_axis: [1.0, 0.0, 0.0], v_axis: [0.0, 1.0, 0.0] };
    let sheet = super::planar_sheet(plane, [[0.0, 1.0], [0.0, 1.0]], uv, uv.map(|[x, y]| [x, y, 0.0]));
    let mut bad = sheet.clone();
    face_loop(&mut bad).swap(1, 2);
    let disconnected = bad.validate().is_err();
    bad = sheet.clone();
    face_loop(&mut bad)[1].forward = false;
    let reversed = bad.validate().is_err();
    bad = sheet.clone();
    face_loop(&mut bad).pop();
    let open = bad.validate().is_err();
    bad = sheet.clone();
    bad.regions.push(Region { shells: vec![0], void: false });
    let open_outer = bad.validate().is_err();
    bad = solid.clone();
    bad.regions.pop();
    let closed_one_region = bad.validate().is_err();
    bad = solid.clone();
    bad.regions.push(Region { shells: vec![], void: true });
    let no_outer = bad.validate().is_err();
    bad = hollow.clone();
    bad.regions[2].shells.push(1);
    let shell_twice = bad.validate().is_err();
    bad = hollow.clone();
    bad.regions[1].shells.pop();
    bad.regions.pop();
    let unlisted = bad.validate().is_err();
    bad = solid.clone();
    let Shell::Faces { faces, .. } = &mut bad.shells[0] else { unreachable!() };
    faces.push(OrientedFace { face: 0, forward: false });
    let face_twice = bad.validate().is_err();
    faces_mut(&mut bad).push(OrientedFace { face: 0, forward: true });
    let face_three_times = bad.validate().is_err();
    bad = solid.clone();
    bad.edges[0].interval = [0.0, 0.0];
    let empty_edge = bad.validate().is_err();
    println!("invalid\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}", u8::from(disconnected), u8::from(reversed),
        u8::from(open), u8::from(open_outer), u8::from(closed_one_region), u8::from(no_outer), u8::from(shell_twice),
        u8::from(unlisted), u8::from(face_twice), u8::from(face_three_times), u8::from(empty_edge));
    Ok(())
}

fn tetra(hollow: bool) -> Brep {
    let mut record = Brep {
        version: VERSION, tolerance: 1e-7,
        regions: vec![Region { shells: vec![0], void: false }, Region { shells: vec![0], void: false }],
        shells: vec![], faces: vec![], edges: vec![], vertices: vec![],
    };
    add_tetra(&mut record, TETRA, FACES);
    if hollow {
        add_tetra(&mut record, TETRA.map(|point| point.map(|x| 0.2 + 0.1 * x)), FACES.map(|[a, b, c]| [c, b, a]));
        record.regions[1].shells.push(1);
        record.regions.push(Region { shells: vec![1], void: true });
    }
    record
}

fn add_tetra(record: &mut Brep, points: [[f64; 3]; 4], cycles: [[usize; 3]; 4]) {
    let mut vertices = [None; 4];
    let mut by_ends = BTreeMap::new();
    let mut faces = Vec::new();
    for cycle in cycles {
        let face = record.faces.len() as u32;
        let [o, p, q] = cycle.map(|i| points[i]);
        let du = unit(super::sub(p, o));
        let dv = super::cross(unit(super::cross(super::sub(p, o), super::sub(q, o))), du);
        let uv = |x: [f64; 3]| [super::dot(super::sub(x, o), du), super::dot(super::sub(x, o), dv)];
        let mut uses = Vec::new();
        for position in 0..3 {
            let [a, b] = [cycle[position], cycle[(position + 1) % 3]];
            let (edge, forward) = if let Some(&edge) = by_ends.get(&(b, a)) {
                (edge, false)
            } else {
                let id = record.edges.len() as u32;
                let endpoints = [a, b].map(|i| *vertices[i].get_or_insert_with(|| {
                    let vertex = record.vertices.len() as u32;
                    record.vertices.push(Vertex { point: points[i], tolerance: 1e-7 });
                    vertex
                }));
                record.edges.push(Edge {
                    curve: Curve::Line { start: points[a], end: points[b] }, nurbs: None, interval: [0.0, 1.0],
                    vertices: endpoints, tolerance: 1e-7, uses: vec![],
                });
                by_ends.insert((a, b), id);
                (id, true)
            };
            let [start, end] = if forward { [a, b] } else { [b, a] };
            uses.push(OrientedEdge {
                edge, forward, pcurve: Curve2::Spline { knots: vec![0.0, 0.0, 1.0, 1.0], points: vec![uv(points[start]), uv(points[end])] },
            });
            record.edges[edge as usize].uses.push(EdgeUseRef { face, r#loop: 0, position: position as u32, upper: !forward });
        }
        faces.push(OrientedFace { face, forward: true });
        record.faces.push(Face {
            surface: Surface::Plane { origin: o, u_axis: du, v_axis: dv },
            nurbs: None, domain: [[-2.0, 2.0], [-2.0, 2.0]], loops: vec![Loop::Edges { edges: uses }],
        });
    }
    record.shells.push(Shell::Faces { faces, wires: vec![] });
}

fn unit(a: [f64; 3]) -> [f64; 3] {
    let length = super::dot(a, a).sqrt();
    a.map(|x| x / length)
}

fn face_loop(record: &mut Brep) -> &mut Vec<OrientedEdge> {
    let Loop::Edges { edges } = &mut record.faces[0].loops[0] else { unreachable!() };
    edges
}

fn faces_mut(record: &mut Brep) -> &mut Vec<OrientedFace> {
    let Shell::Faces { faces, .. } = &mut record.shells[0] else { unreachable!() };
    faces
}
