use solidcore::{
    Kernel, Point3,
    primitive::api_primitives::create_sphere,
    topology::{Brep, FaceId, VertexuseId, brep::validation::{CheckLevel, check_brep},
        edgeuse::p1 as eu, face::p2 as face, loopuse, vertexuse},
};
use solidcore_record::brep::{Loop, Vertex};

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let mut result = Vec::new();
    for case in 0..5 {
        let mut record = super::face_loop_validation::make_face(12);
        if case >= 3 {
            let point = if case == 3 { [3., 2., 0.01] } else { [11., 4., 0.1] };
            let index = record.vertices.len() as u32;
            record.vertices.push(Vertex { point, tolerance: 1e-7 });
            record.faces[0].loops.push(Loop::Vertex { vertex: index });
        }
        let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true).unwrap();
        let id = order.faces[0];
        let (primary, mate) = face::faceuses(&body, id).unwrap();
        let sense = if case == 2 { mate.unwrap() } else { primary.unwrap() };
        let loops = eu::faceuse_loopuses(&body, sense, false, None).unwrap();
        let selected = if case >= 3 { order.vertices[4] } else { order.vertices[0] };
        let vu = loopuse::vertexuses(&body, loops[usize::from(case >= 3)], None).unwrap()
            .into_iter().flatten().find(|&id| vertexuse::vertex(&body, id).unwrap() == Some(selected)).unwrap();
        if case == 1 {
            let use_ = vertexuse::edgeuse(&body, vu).unwrap().unwrap();
            eu::delete_uv_trim_curve(&mut body, use_).unwrap();
        }
        if case == 2 {
            body.vertex_mut(selected).unwrap().point = Point3::new(0.25, 0.125, 0.01);
        }
        let uv = vertexuse::compute_uv_point(&kernel, &mut body, vu, true);
        if case == 1 {
            let use_ = vertexuse::edgeuse(&body, vu).unwrap().unwrap();
            assert!(eu::uv_trim_curve(&body, use_).unwrap().0.is_some());
        }
        let report = check_brep(&mut kernel, &mut body, CheckLevel::Level0).unwrap();
        let ran = report.assert_valid.is_some();
        let failed = |test| report.reports.reports().iter().any(|r| r.reporting_type == 16002 && r.test_index == test && !r.ok);
        result.extend([f64::from(ran), f64::from(failed(12)), f64::from(failed(13))]);
        result.extend(uv.map_or([0., 0., 0.], |uv| [1., uv.x, uv.y]));
    }
    super::row("brep-face-vertex-uses", result);

    let mut sphere = create_sphere(&mut kernel, Point3::ZERO, 2.).unwrap();
    let id = sphere.face_list()[0];
    let side = face::faceuses(&sphere, id).unwrap().0.unwrap();
    let loop_id = eu::faceuse_loopuses(&sphere, side, false, None).unwrap()[0];
    let uses = loopuse::vertexuses(&sphere, loop_id, None).unwrap().into_iter().flatten().collect::<Vec<_>>();
    let mut samples = uses.into_iter().map(|vu| mapped(&kernel, &mut sphere, id, vu)).collect::<Vec<_>>();
    samples.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    super::row("brep-face-vertex-use-sphere", samples.into_iter().flatten());
}

fn mapped(k: &Kernel, body: &mut Brep, face: FaceId, use_: VertexuseId) -> [f64; 3] {
    let vertex = vertexuse::vertex(body, use_).unwrap().unwrap();
    let height = body.vertex(vertex).unwrap().point.z;
    let uv = vertexuse::compute_uv_point(k, body, use_, true).unwrap();
    let domain = face::uv_domain(body, face).unwrap();
    [height, (uv.x - domain.u_min()) / domain.x_length(), (uv.y - domain.v_min()) / domain.y_length()]
}
