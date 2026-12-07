use solidcore_record::Vec3;
use solidcore_tess::{Mesh, MeshTolerance, plan};

pub(super) fn run() {
    let mesh = Mesh {
        positions: vec![Vec3::new(0., 0., 0.), Vec3::new(1., 2., 3.), Vec3::new(4., 5., 6.)],
        edge_faces: vec![vec![1, 0], vec![0], vec![], vec![1, 2], vec![0, 1, 2]],
        ..Default::default()
    };
    for face in 0..4 {
        super::row(&format!("mesh-face-edges-{face}"), mesh.face_edges(face).into_iter().map(|edge| edge as f64));
    }
    for (name, triangle) in [("valid", [2, 0, 1]), ("repeated", [2, 0, 2]), ("invalid", [0, 1, 3])] {
        let data = mesh.tri(&triangle);
        let coordinates = data.into_iter().flatten().flat_map(|p| [p.x, p.y, p.z]);
        super::row(&format!("mesh-triangle-{name}"), [f64::from(data.is_some())].into_iter().chain(coordinates));
    }
    let (body, _) = solidcore_ops::make_cylinder([0.; 3], 2., 3.).unwrap().to_record().unwrap();
    let (plan, _) = plan(&body, &MeshTolerance::chord(0.05), 4.).unwrap();
    let (mesh, refused) = plan.evaluate();
    assert!(refused.is_empty(), "{refused:?}");
    let mut faces: Vec<usize> = (0..body.faces.len()).map(|face| mesh.face_edges(face as u32).len()).collect();
    let mut edges: Vec<usize> = mesh.edge_faces.iter().map(Vec::len).collect();
    faces.sort_unstable();
    edges.sort_unstable();
    super::row("mesh-cylinder-face-counts", faces.into_iter().map(|count| count as f64));
    super::row("mesh-cylinder-edge-counts", edges.into_iter().map(|count| count as f64));
}
