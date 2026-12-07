use solidcore_tess::{MeshSpec, mesh};

pub(super) fn run() {
    let (body, _) = solidcore_ops::make_box([0.; 3], [8., 6., 4.]).unwrap().to_record().unwrap();
    let size = 116_f64.sqrt();
    let spec = MeshSpec::chord(0.01);
    let (plan, stats) = mesh(&body, &spec, size, None).unwrap();
    let (mesh, refused) = plan.welded().unwrap();
    let mut longest = 0_f64;
    let mut shortest_angle = f64::INFINITY;
    let mut triangle_area = 0.;
    let mut volume = 0.;
    for triangle in mesh.triangles {
        let [a,b,c] = triangle.map(|i| solidcore_convert::vec3(mesh.positions[i as usize]));
        let [u,v,w] = [b-a,c-b,a-c];
        longest = longest.max(u.length()).max(v.length()).max(w.length());
        for (p,q) in [(u,-w), (v,-u), (w,-v)] {
            shortest_angle = shortest_angle.min(p.cross(q).length().atan2(p.dot(q)));
        }
        triangle_area += u.cross(v).length() / 2.;
        volume += a.dot(b.cross(c)) / 6.;
    }
    let face_count = mesh.tri_face.iter().collect::<std::collections::BTreeSet<_>>().len();
    super::row("quality-mesh-default", [
        spec.min_angle.to_radians(), longest, shortest_angle, triangle_area, volume,
        face_count as f64, mesh.edges.len() as f64, stats.unshaped.len() as f64, refused.len() as f64,
    ]);
    for (name, spec) in [
        ("invalid-chord", MeshSpec::chord(0.)),
        ("invalid-size", MeshSpec { size: Some(f64::INFINITY), ..spec }),
        ("invalid-angle", MeshSpec { min_angle: 31., ..spec }),
    ] {
        super::row(&format!("quality-mesh-{name}"), [f64::from(solidcore_tess::mesh(&body, &spec, size, None).is_ok())]);
    }
}
