use solidcore::{Vec3, eval::{Curve, Curve2, Surface, query::{Edge, Face, Loop, Query, Record, Use}}};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut record = Record::default();
    for (height, hole) in [(0.0, true), (0.08, false)] {
        let support = Surface::Plane { origin: [0.0, 0.0, height], u_axis: [1.0, 0.0, 0.0], v_axis: [0.0, 1.0, 0.0] };
        let mut loops = vec![boundary(&mut record, height, [[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]])];
        if hole {
            loops.push(boundary(&mut record, height, [[1.0, 1.0], [1.0, 3.0], [3.0, 3.0], [3.0, 1.0]]));
        }
        record.faces.push(Face { parameters: Some(support.clone()), surface: Some(support),
            domain: [[0.0, 4.0], [0.0, 4.0]], forward: Some(true), loops });
    }
    let query = Query::new(record);
    for (name, [x, y, z], accept) in [
        ("two-ordered", [0.5, 0.5, 0.07], 0.1),
        ("equal-distance", [0.5, 0.5, 0.04], 0.1),
        ("hole", [2.0, 2.0, 0.03], 0.1),
        ("near-hole-rim", [1.03, 2.0, 0.06], 0.1),
        ("outside-spatial-radius", [1.08, 2.0, 0.08], 0.1),
        ("outside-outer-trim", [-0.03, 2.0, 0.03], 0.1),
        ("outside-all", [0.5, 0.5, 0.25], 0.1),
        ("exact-interior", [0.5, 0.5, 0.0], 0.0),
    ] {
        let contacts = query.faces_at(Vec3::new(x, y, z), accept);
        print!("{name}\t{}", contacts.len());
        for (distance, face) in contacts {
            print!("\t{face}\t{distance:.17}");
        }
        println!();
    }
    Ok(())
}

fn boundary(record: &mut Record, z: f64, uv: [[f64; 2]; 4]) -> Loop {
    let mut uses = Vec::new();
    for i in 0..uv.len() {
        let a = uv[i];
        let b = uv[(i + 1) % uv.len()];
        let edge = record.edges.len();
        record.edges.push(Edge { curve: Some(Curve::Line { start: [a[0], a[1], z], end: [b[0], b[1], z] }),
            interval: [0.0, 1.0], faces: vec![record.faces.len()] });
        uses.push(Use { edge, forward: true, pcurve: Curve2::Spline { knots: vec![0.0, 0.0, 1.0, 1.0], points: vec![a, b] } });
    }
    Loop::Edges(uses)
}
