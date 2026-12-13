use solidcore_record::step::model::{BodyKind, Bound};

pub(super) fn run(record_prefix: &str) {
    let text = include_str!("../../Step/step_voids.stp").replace(
        "ENDSEC;\nEND-ISO-10303-21;",
        &format!("{}ENDSEC;\nEND-ISO-10303-21;", include_str!("../../Step/step_file_topology_addendum.txt")),
    );
    let model = step_export::import(text.as_bytes(), &step_export::Limits::default()).unwrap();
    let mut bodies = Vec::new();
    let mut shells = Vec::new();
    let mut faces = Vec::new();
    let mut edges = Vec::new();
    let mut vertices = Vec::new();
    for body in &model.bodies {
        let kind = match body.kind {
            BodyKind::ManifoldSolid => 0,
            BodyKind::SolidWithVoids => 1,
            BodyKind::Faceted => 2,
            BodyKind::ShellModel => 3,
        };
        let explicit_edges = body.edges.iter().filter(|edge| edge.step_id != 0);
        bodies.extend([body.step_id, kind, body.shells.len() as u64, body.faces.len() as u64,
            explicit_edges.clone().count() as u64, body.vertices.len() as u64]);
        for shell in &body.shells {
            shells.extend([body.step_id, shell.step_id, u64::from(shell.closed), u64::from(shell.orientation), shell.faces.len() as u64]);
            shells.extend(shell.faces.iter().map(|&index| body.faces[index].step_id));
        }
        for face in &body.faces {
            faces.extend([body.step_id, face.step_id, model.file_pcurves.face_surfaces.get(&face.step_id).copied().unwrap_or(0),
                u64::from(face.same_sense), face.loops.len() as u64]);
            for bound in &face.loops {
                faces.extend([u64::from(bound.outer), u64::from(bound.orientation)]);
                match &bound.bound {
                    Bound::Edges(uses) if uses.iter().all(|edge_use| body.edges[edge_use.edge].step_id == 0) => {
                        faces.extend([1, uses.len() as u64]);
                        for edge_use in uses {
                            let edge = &body.edges[edge_use.edge];
                            let start = if edge_use.forward { edge.start } else { edge.end };
                            faces.push(body.vertices[start].step_id);
                        }
                    }
                    Bound::Edges(uses) => {
                        faces.extend([0, uses.len() as u64]);
                        for edge_use in uses {
                            faces.extend([body.edges[edge_use.edge].step_id, u64::from(edge_use.forward)]);
                        }
                    }
                    Bound::Vertex(vertex) => faces.extend([2, body.vertices[*vertex].step_id]),
                }
            }
        }
        for edge in explicit_edges {
            edges.extend([body.step_id, edge.step_id, body.vertices[edge.start].step_id,
                body.vertices[edge.end].step_id, u64::from(edge.same_sense)]);
        }
        for vertex in &body.vertices {
            vertices.extend([body.step_id, vertex.step_id]);
        }
    }
    for (name, values) in [("bodies", bodies), ("shells", shells), ("faces", faces), ("edges", edges), ("vertices", vertices)] {
        emit(name, values);
    }
    emit("failures", model.skipped.iter().map(|item| item.step_id));
    emit("assembly", [model.assembly_instances as u64]);
    emit("dangling", model.diagnostics.iter().filter_map(|diagnostic|
        Some([diagnostic.step_id?, diagnostic.message.strip_prefix("dangling reference #")?.parse::<u64>().ok()?])).flatten());
    let names: Vec<_> = model.bodies.iter().map(|body| &body.name).collect();
    println!("{record_prefix}topology-names\t{}", serde_json::to_string(&names).unwrap());
    print!("topology-units");
    for body in &model.bodies {
        print!("\t{}\t{:.17e}", body.step_id, body.unit_mm);
    }
    println!();
}

fn emit(name: &str, values: impl IntoIterator<Item = u64>) {
    print!("topology-{name}");
    for value in values {
        print!("\t{value}");
    }
    println!();
}
