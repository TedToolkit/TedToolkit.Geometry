use solidcore_ops::{
    Error,
    body::{Body, make_box, make_cone, make_cylinder},
    surface_cvs::{Net, Picks, face_net, move_face_cvs, move_face_net},
};
use solidcore_record::brep::{Brep, Loop, Surface};

pub(super) fn run() {
    for (name, model, height, delta) in [
        ("cylinder", make_cylinder([0.; 3], 2., 5.).unwrap(), 5., [0.5, 0., 0.]),
        ("cone", make_cone([0.; 3], 3., 1., 4.).unwrap(), 4., [0.25, -0.125, 0.]),
    ] {
        let before = model.to_record().unwrap().0;
        let face = before.faces.iter().position(|f| matches!(f.surface, Surface::Cone { .. } | Surface::Cylinder { .. })).unwrap();
        let source = face_net(&before, face).unwrap();
        let col = (0..source.cols).find(|&j| (0..source.rows).all(|i| (source.points[i * source.cols + j][2] - height).abs() < 1e-9))
            .expect("a complete top row");
        let after = move_face_net(&before, face, &Picks::Columns(vec![col]), delta, None).unwrap();
        emit_net(&format!("face-control-plane-{name}-net"), &face_net(&after, face).unwrap());
        super::row(&format!("face-control-plane-{name}-body"), body_values(&after));
        let top = face_at_height(&after, height);
        let below = face_at_height(&after, 0.);
        assert!(matches!(after.faces[top].surface, Surface::Plane { .. } | Surface::PlaneThrough { .. }));
        assert_eq!(before.faces[below], after.faces[below]);
        let refused = move_face_net(&before, face, &Picks::Columns(vec![col]), [0., 0., 0.5], None);
        super::row(&format!("face-control-plane-{name}-refusal"), [match refused {
            Err(Error::Unsupported(reason)) if reason.contains("plane") => 1.,
            _ => 0.,
        }]);
    }

    let box_ = make_box([0.; 3], [4., 3., 2.]).unwrap().to_record().unwrap().0;
    let top = face_at_height(&box_, 2.);
    let original = face_net(&box_, top).unwrap();
    let corner = original.points.iter().position(|p| p.iter().zip([4., 3., 2.]).all(|(a, b)| (a - b).abs() < 1e-10)).unwrap();
    let moved = move_face_cvs(&box_, top, &[((corner / original.cols, corner % original.cols), [4., 3., 3.])]).unwrap();
    super::row("face-control-plane-box-body", body_values(&moved));
    let edge = moved.edges.iter().find(|e| {
        let points = e.vertices.map(|vertex| moved.vertices[vertex as usize].point);
        points.iter().any(|p| *p == [4., 3., 3.]) && points.iter().any(|p| *p == [4., 3., 0.])
    }).unwrap();
    let [a, b] = edge.vertices.map(|v| moved.vertices[v as usize].point[2]);
    super::row("face-control-plane-box-edge", [a.min(b), a.max(b)]);
}

fn body_values(record: &Brep) -> [f64; 5] {
    let (body, _) = Body::from_record(record, false).unwrap();
    [record.faces.len() as f64, record.edges.len() as f64, record.vertices.len() as f64,
        if body.is_manifold_solid().unwrap() { 1. } else { 0. }, body.volume(1e-6).unwrap()]
}

fn face_at_height(record: &Brep, height: f64) -> usize {
    record.faces.iter().position(|face| {
        let Some(Loop::Edges { edges }) = face.loops.first() else { return false };
        !edges.is_empty() && edges.iter().all(|edge| record.edges[edge.edge as usize].vertices.iter()
            .all(|&v| (record.vertices[v as usize].point[2] - height).abs() < 1e-9))
    }).unwrap()
}

fn emit_net(name: &str, net: &Net) {
    super::row(name, [net.rows as f64, net.cols as f64, net.weights.len() as f64].into_iter()
        .chain(net.points.iter().flatten().copied()).chain(net.weights.iter().copied()));
}
