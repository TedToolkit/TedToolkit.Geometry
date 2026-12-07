use solidcore_record::brep::{Brep, Curve, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace, Region, Shell, Surface, VERSION, Vertex};

pub(super) fn joined_sheets(rays: &[[f64; 2]], radial_faces: &[u32]) -> Brep {
    let mut record = Brep {
        version: VERSION, tolerance: 1e-7, regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![], faces: vec![], edges: vec![],
        vertices: vec![vertex([0.0; 3]), vertex([0.0, 0.0, 1.0])],
    };
    record.edges.push(line(&record.vertices, 0, 1));
    let uv = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    for (face, &[x, y]) in rays.iter().enumerate() {
        let n = record.vertices.len() as u32;
        record.vertices.extend([vertex([x, y, 1.0]), vertex([x, y, 0.0])]);
        let mut indices = [0; 4];
        for (i, (a, b)) in [(1, n), (n, n + 1), (n + 1, 0)].into_iter().enumerate() {
            indices[i + 1] = record.edges.len() as u32;
            let mut edge = line(&record.vertices, a, b);
            edge.uses.push(occurrence(face as u32, (i + 1) as u32));
            record.edges.push(edge);
        }
        record.faces.push(Face {
            surface: Surface::Plane { origin: [0.0; 3], u_axis: [0.0, 0.0, 1.0], v_axis: [x, y, 0.0] },
            nurbs: None, domain: [[0.0, 1.0], [0.0, 1.0]],
            loops: vec![Loop::Edges { edges: (0..4).map(|i| OrientedEdge {
                edge: indices[i], forward: true,
                pcurve: Curve2::Spline { knots: vec![0.0, 0.0, 1.0, 1.0], points: vec![uv[i], uv[(i + 1) % 4]] },
            }).collect() }],
        });
    }
    record.edges[0].uses = radial_faces.iter().map(|&face| occurrence(face, 0)).collect();
    record.shells.push(Shell::Faces {
        faces: (0..rays.len() as u32).map(|face| OrientedFace { face, forward: true }).collect(), wires: vec![],
    });
    record
}

fn vertex(point: [f64; 3]) -> Vertex {
    Vertex { point, tolerance: 1e-7 }
}

fn line(vertices: &[Vertex], start: u32, end: u32) -> Edge {
    Edge {
        curve: Curve::Line { start: vertices[start as usize].point, end: vertices[end as usize].point },
        nurbs: None, interval: [0.0, 1.0], vertices: [start, end], tolerance: 1e-7, uses: vec![],
    }
}

fn occurrence(face: u32, position: u32) -> EdgeUseRef {
    EdgeUseRef { face, r#loop: 0, position, upper: false }
}
