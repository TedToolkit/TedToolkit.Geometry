use solidcore::{
    Brep, FaceId, Kernel, Point3,
    curve::curve::Curve,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::{CPoint, NOW}},
    primitive::{api_curves::create_line_segment, api_primitives::{create_sphere, create_torus}},
    topology::{VertexuseId, edgeuse::p1 as eu, face::p2 as face, loopuse, vertexuse},
};
use solidcore_record::brep::{Loop, Vertex};

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let mut plane_rows = Vec::new();
    for case in 0..6 {
        let mut record = super::face_loop_validation::make_face(if case == 2 { 0 } else { 12 });
        if case == 4 {
            record.vertices.push(Vertex { point: [3., 2., 0.], tolerance: 1e-7 });
            record.faces[0].loops.push(Loop::Vertex { vertex: 4 });
        }
        let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true).unwrap();
        let id = order.faces[0];
        let target = order.vertices[if case == 2 || case == 4 { 4 } else { 0 }];
        let vu = in_loop(&body, id, case == 1 || case == 5, usize::from(case == 2 || case == 4))
            .into_iter().find(|&vu| vertexuse::vertex(&body, vu).unwrap() == Some(target)).unwrap();
        if case == 3 {
            let use_ = vertexuse::edgeuse(&body, vu).unwrap().unwrap();
            eu::delete_uv_trim_curve(&mut body, use_).unwrap();
        }
        if case == 5 {
            body.vertex_mut(target).unwrap().point = Point3::new(0.25, 0.125, 0.01);
        }
        plane_rows.extend(observe(&kernel, &mut body, id, vu, false));
    }
    super::row("brep-uv-sector-plane", plane_rows);

    for (name, mut body) in [
        ("sphere", create_sphere(&mut kernel, Point3::ZERO, 2.).unwrap()),
        ("torus", create_torus(&mut kernel, Point3::ZERO, 8., 2.).unwrap()),
    ] {
        let id = body.face_list()[0];
        let mut rows = in_loop(&body, id, false, 0).into_iter()
            .map(|vu| observe(&kernel, &mut body, id, vu, true)).collect::<Vec<_>>();
        rows.sort_by(|a, b| a[4].total_cmp(&b[4]).then(a[5].total_cmp(&b[5])));
        super::row(&format!("brep-uv-sector-{name}"), rows.into_iter().flatten());
    }

    let mut crossed = Vec::new();
    for both in [false, true] {
        let mut body = create_torus(&mut kernel, Point3::ZERO, 8., 2.).unwrap();
        let id = body.face_list()[0];
        let domain = face::uv_domain(&body, id).unwrap();
        for vu in in_loop(&body, id, false, 0) {
            let io = vertexuse::compute_uv_sector(&kernel, &mut body, vu, true).unwrap().io;
            if io.beg_edge_uv_point.distance(domain.min()) > 1e-9 {
                continue;
            }
            let surface = body.face(id).unwrap().surface.as_ref().unwrap();
            let (point, du, dv) = surface.evaluate_1st_derivatives(&kernel, io.beg_edge_uv_point, true, true).unwrap();
            for (use_, parameter, departure) in [(io.beg_edgeuse.unwrap(), io.beg_edge_param, du + dv),
                (io.end_edgeuse.unwrap(), io.end_edge_param, if both { -du - dv } else { -du + dv })] {
                let edge_id = body.edgeuse(use_).unwrap().edge.unwrap();
                let edge = body.edge_mut(edge_id).unwrap();
                let (a, b) = if parameter == edge.interval.min() { (point, point + departure) } else { (point + departure, point) };
                let curve = Curve::from(create_line_segment(a, b).unwrap());
                edge.interval = curve.natural_interval();
                edge.curve = Some(curve);
            }
            let row = observe(&kernel, &mut body, id, vu, true);
            assert_eq!(row[3], if both { 3. } else { 1. });
            crossed.extend(row);
            break;
        }
    }
    assert_eq!(crossed.len(), 26);
    super::row("brep-uv-sector-torus-crossed", crossed);

    let mut turned = create_sphere(&mut kernel, Point3::ZERO, 2.).unwrap();
    let face = turned.face_list()[0];
    let seam = turned.edge_list()[0];
    let original = turned.edge(seam).unwrap();
    let curve = original.curve.as_ref().unwrap();
    let first = curve.evaluate_point(&kernel, original.interval.min()).unwrap();
    let last = curve.evaluate_point(&kernel, original.interval.max()).unwrap();
    let controls = [first, first + solidcore::Vec3::Y, last + solidcore::Vec3::Y, last];
    let points = controls.into_iter().map(|p| CPoint::new(p.x, p.y, p.z, NOW)).collect();
    let seam_curve = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(points, 3,
        vec![0., 0., 0., 0., 1., 1., 1., 1.]).unwrap(), 3, false));
    let edge = turned.edge_mut(seam).unwrap();
    edge.interval = seam_curve.natural_interval();
    edge.curve = Some(seam_curve);
    let mut rows = in_loop(&turned, face, false, 0).into_iter()
        .map(|vu| observe(&kernel, &mut turned, face, vu, true)).collect::<Vec<_>>();
    rows.sort_by(|a, b| a[5].total_cmp(&b[5]));
    assert!(rows.iter().all(|row| (row[4] - 0.25).abs() < 1e-7 && (row[6] - 0.25).abs() < 1e-7));
    super::row("brep-uv-sector-sphere-turned", rows.into_iter().flatten());
}

fn in_loop(body: &Brep, id: FaceId, reversed: bool, index: usize) -> Vec<VertexuseId> {
    let (first, other) = face::faceuses(body, id).unwrap();
    let side = if reversed { other } else { first }.unwrap();
    let loop_id = eu::faceuse_loopuses(body, side, false, None).unwrap()[index];
    loopuse::vertexuses(body, loop_id, None).unwrap().into_iter().flatten().collect()
}

fn observe(k: &Kernel, body: &mut Brep, id: FaceId, vu: VertexuseId, normalized: bool) -> [f64; 13] {
    let result = vertexuse::compute_uv_sector(k, body, vu, true).unwrap();
    let io = result.io;
    let domain = face::uv_domain(body, id).unwrap();
    let uv = |u, v| if normalized {
        [canonical((u - domain.u_min()) / domain.x_length()), canonical((v - domain.v_min()) / domain.y_length())]
    } else { [u, v] };
    let [u0, v0] = uv(io.beg_edge_uv_point.x, io.beg_edge_uv_point.y);
    let [u1, v1] = if result.success { uv(io.end_edge_uv_point.x, io.end_edge_uv_point.y) } else { [u0, v0] };
    let closed = 1 * u8::from(io.vertex_on_closed_u) + 2 * u8::from(io.vertex_on_closed_v);
    let missing = 1 * u8::from(io.sector_missing_seam_u) + 2 * u8::from(io.sector_missing_seam_v);
    [f64::from(result.success), io.sector_ang_deg.to_radians(), f64::from(closed),
        f64::from(missing), u0, v0, u1, v1, io.beg_edge_uv_tan.x, io.beg_edge_uv_tan.y,
        io.end_edge_uv_tan.x, io.end_edge_uv_tan.y, f64::from(io.vertex_on_pole)]
}

fn canonical(value: f64) -> f64 {
    let rounded = value.round();
    if (value - rounded).abs() < 1e-10 { rounded } else { value }
}
