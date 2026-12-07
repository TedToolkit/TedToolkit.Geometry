use solidcore::{
    Brep, Kernel,
    curve::{curve::Curve, line::Line},
    error::EntityRef,
    geom::{attribute::AttributeStore, extent1d::Extent1d},
    math::{UNDEF_DOUBLE, Vec3},
    nurbs::b_spline_surface_n_lib::p2::OrientType,
    topology::{
        EdgeId, VertexId,
        brep::{
            p3::make_wire_edge_vertex,
            p5::create_wire_edge_from_curve,
            validation::{CheckLevel, check_brep, edge_tube_reaches, vertex_ball_reaches},
        },
        brep_cache::{CacheObject, arena_identity},
        edge::{self, NotifyEnv},
        edgeuse::p1::{faceuse_edgeuses, mate},
        face::p2::upward_faceuse,
        topology::NotifyRecords,
        vertexuse::{calc_vertex_edge_gap, calc_vertex_face_gap},
    },
};

#[path = "joined_sheet_fixture.rs"]
mod joined_sheet_fixture;

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let mut vertex_results = Vec::new();
    for (with_face, gap, radius, zone) in [
        (false, 0.04, 0.02, 1e-7), (false, 0.04, 0.08, 1e-7),
        (true, 0.04, 0.02, 1e-7), (true, 0.04, 0.08, 1e-7),
        (false, 0.05, 0.04, 0.03), (false, 0., 0.08, 1e-7),
    ] {
        let mut body = make_body(&mut kernel, with_face);
        if !with_face {
            add_wire(&mut kernel, &mut body, Vec3::ZERO, Vec3::X, zone);
        }
        let point = Vec3::new(0.5, gap, if with_face { 0.5 } else { 0. });
        let vertex = body.add_vertex(point).unwrap();
        body.vertex_mut(vertex).unwrap().tolerance = radius;
        vertex_results.push(f64::from(vertex_ball_reaches(&kernel, &mut body, vertex).unwrap()));
    }
    super::row("brep-vertex-clearance", vertex_results);

    let mut edge_results = Vec::new();
    for (with_face, shared, gap, radius, zone) in [
        (false, false, 0.05, 0.02, 1e-7), (false, false, 0.05, 0.08, 1e-7),
        (true, false, 0.05, 0.02, 1e-7), (true, false, 0.05, 0.08, 1e-7),
        (false, false, 0.05, 0.04, 0.03), (false, true, 0., 0.08, 1e-7),
    ] {
        let mut body = make_body(&mut kernel, with_face);
        let z = if with_face { 0.5 } else { 0. };
        let start = Vec3::new(0.2, gap, z);
        let end = Vec3::new(0.8, gap, z);
        let source = add_wire(&mut kernel, &mut body, start, end, radius);
        if shared {
            let vertex = edge::end_vertex(&body, source).unwrap().unwrap();
            let other = extend_wire(&mut kernel, &mut body, vertex, end, Vec3::new(1.2, 0., 0.));
            body.edge_mut(other).unwrap().tolerance = zone;
        } else if !with_face {
            add_wire(&mut kernel, &mut body, Vec3::new(0.2, 0., 0.), Vec3::new(0.8, 0., 0.), zone);
        }
        body.edge_mut(source).unwrap().tolerance = radius;
        edge_results.push(f64::from(edge_tube_reaches(&kernel, &mut body, source).unwrap()));
    }
    super::row("brep-edge-clearance", edge_results);

    let mut tolerance_results = Vec::new();
    let body_tolerance = 5e-5;
    let threshold = solidcore::geom::tol::LARGE_SMALL_SIZE_RATIO * body_tolerance;
    for (gap, radius, zone) in [
        (0.02, 0.8 * threshold, body_tolerance),
        (0.08, threshold, body_tolerance),
        (0.04, 1.5 * threshold, body_tolerance),
        (0.11, 1.5 * threshold, body_tolerance),
        (0.11, 2. * threshold, body_tolerance),
        (0.22, 2.2 * threshold, body_tolerance),
        (0.085, 1.5 * threshold, 0.02),
    ] {
        let mut body = make_body(&mut kernel, false);
        body.set_tolerance(body_tolerance);
        let source = add_wire(&mut kernel, &mut body, Vec3::new(0.5, gap, 0.), Vec3::new(1.5, gap, 0.), body_tolerance);
        let vertex = edge::start_vertex(&body, source).unwrap().unwrap();
        add_wire(&mut kernel, &mut body, Vec3::ZERO, Vec3::X, zone);
        for id in body.vertex_list().to_vec() {
            body.vertex_mut(id).unwrap().tolerance = body_tolerance;
        }
        body.vertex_mut(vertex).unwrap().tolerance = radius;
        body.use_arena_naming().unwrap();
        let report = check_brep(&mut kernel, &mut body, CheckLevel::Level0).unwrap();
        let finding = report.pointer_reports.reports().iter().find(|r| r.test_index == 82 && !r.ok);
        tolerance_results.push(match finding {
            None => 0.,
            Some(r) if r.other.is_none() => 1.,
            Some(r) if r.tol3d != UNDEF_DOUBLE => 2.,
            Some(_) => 3.,
        });
    }
    super::row("brep-vertex-tolerance", tolerance_results);

    let record = joined_sheet_fixture::joined_sheets(&[[1., 0.]], &[0]);
    let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true).unwrap();
    let edge = order.edges[0];
    let range = Extent1d::from_min_max(2., 5.);
    let geometry = Line::create_line_segment(3, Vec3::ZERO, Vec3::Z, Some(&range)).unwrap();
    let data = body.edge_mut(edge).unwrap();
    data.interval = range;
    data.curve = Some(Curve::from(geometry));
    for (index, point) in [(0, Vec3::new(0.08, 0.03, 0.06)), (1, Vec3::new(0.15, -0.07, 0.94))] {
        let vertex = body.vertex_mut(order.vertices[index]).unwrap();
        vertex.point = point;
        vertex.tolerance = 0.5;
    }
    let faceuse = upward_faceuse(&body, order.faces[0]).unwrap().unwrap();
    let first = faceuse_edgeuses(&body, faceuse, false, None).unwrap().into_iter()
        .find(|&id| body.edgeuse(id).unwrap().edge == Some(edge)).unwrap();
    let second = mate(&body, first).unwrap().unwrap();
    let mut gap_results = Vec::new();
    for id in [first, second] {
        let vertexuse = body.edgeuse(id).unwrap().vertexuse.unwrap();
        let edge_gap = calc_vertex_edge_gap(&kernel, &mut body, vertexuse, true, false).unwrap().unwrap();
        let face_gap = calc_vertex_face_gap(&kernel, &mut body, vertexuse, true, false).unwrap().unwrap();
        gap_results.extend([edge_gap.edge_t, edge_gap.gap_3d, face_gap.face_uv.x, face_gap.face_uv.y, face_gap.gap_3d]);
    }
    super::row("brep-edge-use-vertex-gaps", gap_results);
}

pub(super) fn make_body(kernel: &mut Kernel, with_face: bool) -> Brep {
    if with_face {
        let record = joined_sheet_fixture::joined_sheets(&[[1., 0.]], &[0]);
        return solidcore_convert::brep::to_kernel(kernel, &record, true).unwrap().0;
    }
    let mut body = Brep::new_with_infinite_region().unwrap();
    body.set_tolerance(1e-7);
    body
}

pub(super) fn add_wire(k: &mut Kernel, body: &mut Brep, start: Vec3, end: Vec3, tolerance: f64) -> EdgeId {
    let range = Extent1d::from_min_max(0., 1.);
    let line = Line::create_line_segment(3, start, end, Some(&range)).unwrap();
    let edge = create_wire_edge_from_curve(k, body, Curve::from(line), range).unwrap();
    body.edge_mut(edge).unwrap().tolerance = tolerance;
    edge
}

fn extend_wire(k: &mut Kernel, body: &mut Brep, vertex: VertexId, start: Vec3, end: Vec3) -> EdgeId {
    let range = Extent1d::from_min_max(0., 1.);
    let line = Line::create_line_segment(3, start, end, Some(&range)).unwrap();
    let mut env = NotifyEnv {
        records: &mut NotifyRecords::new(),
        attributes: &mut AttributeStore::default(),
        context: None,
        key_of: &|entity| arena_identity(match entity {
            EntityRef::Vertex(v) => CacheObject::Vertex(v),
            EntityRef::Edge(e) => CacheObject::Edge(e),
            _ => CacheObject::Brep,
        }),
    };
    make_wire_edge_vertex(k, body, &mut env, None, vertex, Curve::from(line), &range, OrientType::Same, end).unwrap().0
}
