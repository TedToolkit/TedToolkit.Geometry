use solidcore::{
    Kernel,
    topology::{
        brep::validation::{CheckLevel, check_brep},
        face::{assert_tests::{assert_test_face32, assert_test_face33, assert_test_face38, has_coincident_edges,
            has_coincident_vertices}, p4::assert_test_face37},
    },
};
use solidcore_record::brep::{Brep, Curve, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace,
    Region, Shell, Surface, VERSION, Vertex};

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let mut values = Vec::new();
    for case in 0..9 {
        let record = make_face(case);
        let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true).unwrap();
        let face = order.faces[0];
        let nested = assert_test_face37(&kernel, &mut body, face).unwrap();
        let separate = assert_test_face38(&kernel, &mut body, face).unwrap();
        let reports = check_brep(&mut kernel, &mut body, CheckLevel::Level0).unwrap();
        let shared = reports.reports.reports().iter().any(|r| r.reporting_type == 16002 && r.test_index == 39 && !r.ok);
        values.extend([f64::from(nested), f64::from(separate), f64::from(!shared)]);
    }
    super::row("brep-face-loop-validation", values);
}

pub(super) fn run_coincidence() {
    let mut kernel = Kernel::default();
    let mut values = Vec::new();
    for case in [0, 2, 4, 5, 6, 8, 9, 10, 11] {
        let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &make_face(case), true).unwrap();
        let distinct = assert_test_face32(&body, order.faces[0]).unwrap();
        let reports = check_brep(&mut kernel, &mut body, CheckLevel::Level2).unwrap();
        let spans = reports.reports.reports().iter().any(|r| r.reporting_type == 16002 && r.test_index == 34 && !r.ok);
        values.extend([f64::from(distinct), f64::from(!spans)]);
    }
    super::row("brep-face-boundary-coincidence", values);

    for case in [0, 5, 6, 11, 13, 14, 15, 16, 17, 18] {
        let mut record = make_face(case);
        // SolidCore records store the diameter of the zone. The managed edge stores its radius.
        for edge in &mut record.edges {
            edge.tolerance *= 2.;
        }
        let (body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true)
            .unwrap_or_else(|error| panic!("face boundary pairing case {case}: {error:?}"));
        let face = order.faces[0];
        let vertices = has_coincident_vertices(&body, face, false).unwrap();
        let edges = has_coincident_edges(&kernel, &body, face, false).unwrap();
        let mut pairs = vec![f64::from(assert_test_face33(&kernel, &body, face).unwrap()), vertices.to_survive.len() as f64];
        for (survivor, partner) in vertices.to_survive.iter().zip(&vertices.to_delete) {
            pairs.extend([survivor, partner].map(|id| order.vertices.iter().position(|other| other == id).unwrap() as f64));
        }
        pairs.push(edges.to_survive.len() as f64);
        for (survivor, partner) in edges.to_survive.iter().zip(&edges.to_delete) {
            pairs.extend([survivor, partner].map(|id| order.edges.iter().position(|other| other == id).unwrap() as f64));
        }
        super::row(&format!("brep-face-boundary-pairing-{case}"), pairs);
    }
}

pub(super) fn make_face(case: usize) -> Brep {
    let holes: &[[f64; 4]] = match case {
        0 => &[[1., 2., 3., 4.], [6., 6., 8., 8.]],
        1 => &[[10.5, 3., 11.5, 5.]],
        2 => &[[0., 3., 1., 5.]],
        3 => &[[1., 1., 7., 7.], [3., 3., 4., 4.]],
        4 => &[[2., 2., 5., 5.], [4., 4.5, 7., 8.]],
        5 => &[[1., 1., 3., 3.], [3., 3., 5., 5.]],
        6 => &[[1., 1., 4., 4.], [4., 1., 7., 4.]],
        7 | 9 | 10 | 12 => &[],
        11 => &[[1., 1., 4., 5.], [4., 2., 7., 4.]],
        13 | 15..=18 => &[[2., 2., 5., 5.]; 2],
        14 => &[[2., 2., 5., 5.]; 3],
        19 => &[[1., 1., 9., 9.], [3., 3., 7., 7.], [4., 4., 6., 6.]],
        20 => &[[2., 2., 5., 5.], [6.25, 3., 7., 4.]],
        _ => &[[2., 2., 5., 5.], [5.5, 3., 7., 4.]],
    };
    let mut vertices: Vec<Vertex> = vec![];
    let mut edges = vec![];
    let mut loops = vec![];
    for (index, [x, y, u, v]) in std::iter::once([0., 0., 10., 10.]).chain(holes.iter().copied()).enumerate() {
        let corners = if index == 0 || case == 19 && index == 2 { [[x, y], [u, y], [u, v], [x, v]] }
            else { [[x, y], [x, v], [u, v], [u, y]] };
        let mut uses = vec![];
        for j in 0..4 {
            let [a, b] = [corners[j], corners[(j + 1) % 4]];
            let forward = case != 16 || index != 2;
            let [start, end] = if forward { [a, b] } else { [b, a] };
            let ids = [start, end].map(|[x, y]| {
                let point = [x, y, 0.];
                let found = if case == 5 {
                    vertices.iter().position(|p| p.point == point)
                } else {
                    uses_vertex(&uses, &edges, &vertices, point)
                };
                found.unwrap_or_else(|| {
                    vertices.push(Vertex { point, tolerance: 1e-7 });
                    vertices.len() - 1
                }) as u32
            });
            let (curve, pcurve) = if matches!(case, 8 | 20) && index == 1 && j == 2 {
                let middle = [7. * 0.8, 3.5 * 0.8];
                let knots = vec![0., 0., 0., 1., 1., 1.];
                (Curve::RationalSpline { knots: knots.clone(), homogeneous: vec![
                    [a[0], a[1], 0., 1.], [middle[0], middle[1], 0., 0.8], [b[0], b[1], 0., 1.],
                ] }, Curve2::RationalSpline { knots, homogeneous: vec![
                    [a[0], a[1], 1.], [middle[0], middle[1], 0.8], [b[0], b[1], 1.],
                ] })
            } else if index == 2 && matches!(case, 15 | 17 | 18) {
                let height = match case { 15 => 0.3, 17 => 3e-7, _ => 5e-7 };
                (Curve::Spline { knots: vec![0., 0., 0., 1., 1., 1.], points: vec![
                    [a[0], a[1], 0.], [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2., height], [b[0], b[1], 0.],
                ] }, Curve2::Spline { knots: vec![0., 0., 1., 1.], points: vec![a, b] })
            } else {
                (Curve::Line { start: [start[0], start[1], 0.], end: [end[0], end[1], 0.] },
                    Curve2::Spline { knots: vec![0., 0., 1., 1.], points: vec![a, b] })
            };
            let edge = edges.len() as u32;
            edges.push(Edge {
                curve, nurbs: None, interval: [0., 1.], vertices: ids, tolerance: 1e-7,
                uses: vec![EdgeUseRef { face: 0, r#loop: index as u32, position: j as u32, upper: !forward }],
            });
            uses.push(OrientedEdge { edge, forward, pcurve });
        }
        loops.push(Loop::Edges { edges: uses });
    }
    if case == 7 {
        loops.push(Loop::Vertex { vertex: 0 });
    }
    if case == 9 || case == 10 {
        loops.push(Loop::Vertex { vertex: vertices.len() as u32 });
        vertices.push(Vertex { point: [if case == 9 { 1e-12 } else { 0.5e-12 }, 0., 0.], tolerance: 1e-7 });
    }
    Brep {
        version: VERSION, tolerance: 1e-7, vertices, edges,
        regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }], wires: vec![] }],
        faces: vec![Face { loops, nurbs: None, domain: [[-2., 12.], [-2., 12.]],
            surface: Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] } }],
    }
}

pub(super) fn make_short_face_with_mixed_clocks() -> Brep {
    let mut record = make_face(12);
    record.tolerance = 2e-7;
    for vertex in &mut record.vertices {
        vertex.point = vertex.point.map(|coordinate| coordinate / 10.0);
        vertex.tolerance = 2e-7;
    }
    record.faces[0].domain = [[-0.2, 1.2], [-0.2, 1.2]];
    let Loop::Edges { edges: edge_uses } = &mut record.faces[0].loops[0] else {
        panic!("Planar control has no edge loop");
    };
    for (index, (edge, edge_use)) in record.edges.iter_mut().zip(edge_uses).enumerate() {
        let start = index as f64 * 10.0;
        let end = start + 1.0;
        let knots = vec![start, start, end, end];
        let points = edge.vertices.map(|vertex| record.vertices[vertex as usize].point);
        edge.curve = Curve::Spline { knots: knots.clone(), points: points.to_vec() };
        edge.interval = [start, end];
        // The record's 0.12 mm band becomes a 0.06 mm kernel zone.
        edge.tolerance = 0.12;
        edge_use.pcurve = Curve2::Spline { knots, points: points.map(|[x, y, _]| [x, y]).to_vec() };
    }
    record
}

fn uses_vertex(uses: &[OrientedEdge], edges: &[Edge], vertices: &[Vertex], point: [f64; 3]) -> Option<usize> {
    uses.iter().flat_map(|use_| edges[use_.edge as usize].vertices)
        .map(|id| id as usize).find(|&id| vertices[id].point == point)
}
