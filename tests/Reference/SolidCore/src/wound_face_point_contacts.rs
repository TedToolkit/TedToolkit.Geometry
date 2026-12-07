use solidcore::{Vec3, eval::{Curve, Curve2, Frame, Surface, query::{Edge, Face, Loop, Query, Record, Use}}};
use std::{error::Error, f64::consts::TAU};

pub fn run() -> Result<(), Box<dyn Error>> {
    let frame = Frame { origin: [0.0; 3], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] };
    let [lo, hi] = [TAU - 0.3, TAU + 0.6];
    let corners = [[lo, 1.0], [hi, 1.0], [hi, 3.0], [lo, 3.0]];
    let position = |angle: f64, z| [3.0 * angle.cos(), 3.0 * angle.sin(), z];
    let mut record = Record::default();
    let mut uses = Vec::new();
    for (i, (a, b)) in [(0, 1), (1, 2), (3, 2), (0, 3)].into_iter().enumerate() {
        let a = corners[a];
        let b = corners[b];
        let (curve, interval) = if i % 2 == 0 {
            let mut circle = frame.clone();
            circle.origin[2] = a[1];
            (Curve::Circle { frame: circle, radius: 3.0 }, [a[0], b[0]])
        } else {
            (Curve::Line { start: position(a[0], a[1]), end: position(b[0], b[1]) }, [0.0, 1.0])
        };
        record.edges.push(Edge { curve: Some(curve), interval, faces: vec![0] });
        let [min, max] = interval;
        uses.push(Use { edge: i, forward: i < 2, pcurve: Curve2::Spline { knots: vec![min, min, max, max], points: vec![a, b] } });
    }
    let cylinder = Surface::Cylinder { frame, radius: 3.0 };
    record.faces.push(Face { parameters: Some(cylinder.clone()), surface: Some(cylinder),
        domain: [[lo, hi], [1.0, 3.0]], forward: Some(true), loops: vec![Loop::Edges(uses)] });
    let query = Query::new(record);
    for (name, angle, r, z) in [
        ("before-seam", -0.12_f64, 3.025, 1.5),
        ("after-seam", 0.25, 2.98, 2.0),
        ("just-outside-ruling", 0.605, 3.02, 2.4),
        ("outside-ruling", 0.64, 3.04, 2.4),
        ("past-axial-end", 0.25, 3.01, 3.075),
        ("outside-support", 0.25, 3.09, 2.0),
    ] {
        let point = Vec3::new(r * angle.cos(), r * angle.sin(), z);
        let contacts = query.faces_at(point, 0.05);
        if let [(distance, face)] = contacts.as_slice() {
            let [u, v] = query.face_uv(*face, point, 0.05).ok_or("contact has no support projection")?;
            println!("{name}\t1\t{distance:.17}\t{u:.17}\t{v:.17}");
        } else {
            println!("{name}\t{}", contacts.len());
        }
    }
    Ok(())
}
