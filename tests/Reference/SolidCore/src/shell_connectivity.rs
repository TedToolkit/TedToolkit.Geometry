use solidcore::{
    Brep as KernelBrep, Kernel, Point3, Vec3,
    curve::{curve::Curve as KernelCurve, line::Line},
    error::EntityRef,
    geom::{assert_array::labels::SHELL_TYPE, attribute::AttributeStore, context::{MarkLock, ALL_MARKS}, extent1d::Extent1d},
    nurbs::b_spline_surface_n_lib::p2::OrientType,
    topology::{
        VertexId, brep::{p2::make_shell_vertex_topology, p3::make_wire_edge, validation::{CheckLevel, check_brep}},
        brep_cache::{CacheObject, arena_identity},
        edge::{self, NotifyEnv}, shell::ShellMembers, topology::NotifyRecords,
        topology_traverser::{Marks, collect_wire_edges, shell_traversal},
    },
};
use solidcore_record::brep::{Brep, Curve, Loop, OrientedFace, Shell, Surface};

pub(super) fn run() {
    let mut k = Kernel::default();
    for case in 0..9 {
        let (mut body, declared, reachable) = match case {
            0..=3 => face_shell(&mut k, case),
            4 | 5 => wire_shell(&mut k, case == 4),
            6 | 7 => (point_shells(case == 7), 0, 0),
            _ => (without_boundary(&mut k), 0, 0),
        };
        let result = check_brep(&mut k, &mut body, CheckLevel::Level0);
        let mut shell_tests = Vec::new();
        let valid = result.is_ok_and(|report| {
            shell_tests = report.reports.reports().iter()
                .filter(|r| r.reporting_type == SHELL_TYPE && !r.ok)
                .map(|r| r.test_index as f64).collect();
            report.is_valid()
        });
        let row = [f64::from(valid), declared as f64, reachable as f64].into_iter().chain(shell_tests);
        super::row(&format!("brep-shell-connectivity-{case}"), row);
    }
}

pub(super) fn face_pair(case: usize) -> Brep {
    let mut combined = super::face_loop_validation::make_face(12);
    let mut second = super::face_loop_validation::make_face(12);
    let offset = if matches!(case, 1 | 2) { 10. } else { 20. };
    let mut vertices = Vec::new();
    for (i, mut vertex) in second.vertices.into_iter().enumerate() {
        if case == 1 && i == 0 {
            vertices.push(2);
            continue;
        }
        let [x, y, z] = vertex.point;
        vertex.point = [x + offset, y + offset, z];
        vertices.push(combined.vertices.len() as u32);
        combined.vertices.push(vertex);
    }
    for mut edge in second.edges {
        edge.vertices = edge.vertices.map(|v| vertices[v as usize]);
        let Curve::Line { start, end } = &mut edge.curve else { unreachable!() };
        *start = combined.vertices[edge.vertices[0] as usize].point;
        *end = combined.vertices[edge.vertices[1] as usize].point;
        edge.uses[0].face = 1;
        combined.edges.push(edge);
    }
    let mut face = second.faces.pop().unwrap();
    if let Surface::Plane { origin, .. } = &mut face.surface {
        *origin = [offset, offset, 0.];
    }
    let Loop::Edges { edges } = &mut face.loops[0] else { unreachable!() };
    for edge in edges {
        edge.edge += 4;
    }
    combined.faces.push(face);
    let Shell::Faces { faces, .. } = &mut combined.shells[0] else { unreachable!() };
    faces.push(OrientedFace { face: 1, forward: true });
    combined
}

fn face_shell(k: &mut Kernel, case: usize) -> (KernelBrep, usize, usize) {
    let (mut body, order) = solidcore_convert::brep::to_kernel(k, &face_pair(case), true).unwrap();
    if case == 3 {
        make_wire(k, &mut body, order.vertices[2], order.vertices[4]);
    }
    let shell = body.shells().iter().find(|(_, s)| {
        s.get_faceuses().is_ok_and(|uses| !uses.is_empty())
    }).unwrap().0;
    let declared = body.shell(shell).unwrap().get_faceuses().unwrap().len();
    let mut uses = Vec::new();
    let mut marks = Marks::default();
    let mut lock = MarkLock::new(std::slice::from_mut(&mut k.context), 0, ALL_MARKS).unwrap();
    shell_traversal(k, &body, &mut marks, order.vertices[0], shell, None, Some(&mut uses), &lock).unwrap();
    lock.release(std::slice::from_mut(&mut k.context)).unwrap();
    (body, declared, uses.len())
}

fn wire_shell(k: &mut Kernel, connected: bool) -> (KernelBrep, usize, usize) {
    let mut body = super::topology_clearance::make_body(k, false);
    let seed = super::topology_clearance::add_wire(k, &mut body, Point3::ZERO, Vec3::X, 1e-7);
    if connected {
        let shared = edge::end_vertex(&body, seed).unwrap().unwrap();
        let (_, end) = make_shell_vertex_topology(&mut body, None).unwrap();
        body.vertex_mut(end).unwrap().point = Point3::new(2., 0., 0.);
        make_wire(k, &mut body, shared, end);
    } else {
        super::topology_clearance::add_wire(k, &mut body, Point3::new(2., 0., 0.), Point3::new(3., 0., 0.), 1e-7);
    }
    body.use_arena_naming().unwrap();
    let mut marks = Marks::default();
    let mut edges = Vec::new();
    let mut lock = MarkLock::new(std::slice::from_mut(&mut k.context), 0, ALL_MARKS).unwrap();
    collect_wire_edges(k, &body, &mut marks, Some(seed), lock.mark_type(), &mut edges, None).unwrap();
    lock.release(std::slice::from_mut(&mut k.context)).unwrap();
    (body, 2, edges.len())
}

fn point_shells(duplicated: bool) -> KernelBrep {
    let mut body = KernelBrep::new_with_infinite_region().unwrap();
    body.set_tolerance(1e-7);
    let (_, vertex) = make_shell_vertex_topology(&mut body, None).unwrap();
    if duplicated {
        let (shell, other) = make_shell_vertex_topology(&mut body, None).unwrap();
        let ShellMembers::Vertexuse(vu) = body.shell(shell).unwrap().members else { unreachable!() };
        body.vertexuse_mut(vu).unwrap().vertex = Some(vertex);
        body.vertex_mut(vertex).unwrap().vertexuses.push(vu);
        body.remove_vertex_record(other).unwrap();
    }
    body.use_arena_naming().unwrap();
    body
}

fn without_boundary(k: &mut Kernel) -> KernelBrep {
    let (mut body, order) = solidcore_convert::brep::to_kernel(k, &super::face_loop_validation::make_face(12), true).unwrap();
    let first = body.face(order.faces[0]).unwrap().faceuse.unwrap();
    body.faceuse_mut(first).unwrap().loopuses.clear();
    body
}

fn make_wire(k: &mut Kernel, body: &mut KernelBrep, start: VertexId, end: VertexId) {
    let range = Extent1d::from_min_max(0., 1.);
    let line = Line::create_line_segment(3, body.vertex(start).unwrap().point, body.vertex(end).unwrap().point, Some(&range)).unwrap();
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
    make_wire_edge(k, body, &mut env, None, start, end, KernelCurve::from(line), &range, OrientType::Same).unwrap();
}
