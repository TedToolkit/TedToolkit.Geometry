use solidcore::{
    Kernel,
    curve::{curve::Curve, line::Line},
    geom::extent1d::Extent1d,
    math::Vec3,
    topology::{brep::validation::update_tolerances_after_boolean, edge},
};

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let mut rows = Vec::new();
    for (short, wide, move_trim, edge_zone) in [
        (0., 0.5, false, 1e-4),
        (3e-3, 0.5, false, 1e-4),
        (3e-3, 0.5, true, 1e-4),
        (0., 0.1, false, 1e-4),
        (0., 0.5, false, 0.1),
        (0.12, 0.5, false, 1e-4),
    ] {
        let mut body = super::tolerance_gap_pass::make_body(&mut kernel, 1e-4, 0., 0., 0., 1e-4, None);
        let e = body.edge_list()[0];
        let (vertex, far) = edge::start_end_vertices(&body, e).unwrap();
        let vertex = vertex.unwrap();
        let far = far.unwrap();
        body.vertex_mut(vertex).unwrap().point.x = 0.004;
        body.vertex_mut(vertex).unwrap().tolerance = wide;
        body.edge_mut(e).unwrap().tolerance = edge_zone;
        if short != 0. {
            edge::set_interval(&mut body, e, &Extent1d::from_min_max(short, 1.)).unwrap();
        }
        if move_trim {
            let use_id = *body.edge(e).unwrap().edgeuses.iter()
                .find(|&&eu| body.edgeuse(eu).unwrap().uv_trim_curve.is_some()).unwrap();
            let moved = &mut body.edgeuse_mut(use_id).unwrap().uv_trim_curve;
            let owner = moved.as_ref().unwrap().owner();
            let range = Extent1d::from_min_max(0., 1.);
            let mut curve = Curve::from(Line::create_line_segment(
                2, Vec3::new(0., 0.05, 0.), Vec3::new(1., 0.05, 0.), Some(&range),
            ).unwrap());
            curve.set_owner(owner, None);
            *moved = Some(curve);
        }
        let result = update_tolerances_after_boolean(&mut kernel, &mut body).unwrap();
        let placed = body.vertex(vertex).unwrap();
        rows.extend([
            placed.point.x, placed.point.y, placed.point.z, placed.tolerance,
            body.vertex(far).unwrap().tolerance, body.edge(e).unwrap().tolerance,
            result.max_vertex_edge_gap, result.max_vertex_face_gap,
        ]);
    }
    super::row("brep-boolean-tolerances", rows);
}
