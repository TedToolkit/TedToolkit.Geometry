use solidcore::{
    Kernel, Point3,
    error::EntityRef,
    geom::assert_array::{AssertArray, labels::VERTEX_TYPE},
    primitive::api_primitives::{create_box, create_sphere},
    topology::{
        brep::validation::assert_valid, edgeuse::p1 as eu, face::p2 as face, loopuse,
        trimming_tools::{check_loop, is_loop_uv_gap_within_tolerance},
        vertex::{check_pointers, corner::{is_within_xsect_tol_3d_of_faces, xsect_tol_3d_of_brep}},
    },
};
use solidcore_record::brep::{Brep, Curve, Curve2, Loop, Surface};
use std::collections::HashMap;

pub(super) fn run() {
    let mut kernel = Kernel::default();
    for (case, offset, radius) in [
        (0, 0., 1e-7), (1, 1.3e-5, 2.1e-5), (2, 3e-5, 1e-7),
        (3, 3e-5, 4e-5), (4, 3e-5, 0.0201), (5, 2e-5, 1e-7),
    ] {
        let mut body = create_box(&mut kernel, Point3::ZERO, 1., 2., 3.).unwrap();
        let vertex = body.vertex_list().iter().copied()
            .find(|&id| body.vertex(id).unwrap().point == Point3::ZERO).unwrap();
        body.vertex_mut(vertex).unwrap().point = Point3::new(offset, offset, offset);
        body.vertex_mut(vertex).unwrap().tolerance = radius;
        let (_, gap, _) = is_within_xsect_tol_3d_of_faces(&kernel, &mut body, vertex, true).unwrap();
        let floor = xsect_tol_3d_of_brep(&kernel, &body);
        let entities = body.edge_list().iter().copied().map(EntityRef::Edge)
            .chain(body.face_list().iter().copied().map(EntityRef::Face))
            .chain(body.edgeuses().iter().map(|(id, _)| EntityRef::Edgeuse(id)))
            .chain(body.vertex_list().iter().copied().map(EntityRef::Vertex));
        let keys: HashMap<_, _> = entities.map(|e| (e, body.owner_identity(e))).collect();
        let mut reports = AssertArray::new();
        assert_valid(&mut kernel, &mut body, Some(&mut reports), 2, true, &|e| keys[&e]).unwrap();
        let issue = reports.reports().iter().find(|r| r.reporting_type == VERTEX_TYPE && r.test_index == 1);
        let allowed = issue.map_or_else(|| if radius > 2000. * body.tolerance() { floor } else { floor.max(radius) },
            |r| r.tol3d);
        if let Some(issue) = issue {
            assert!((gap - issue.value).abs() < 1e-12);
        }
        let local_after = body.vertex(vertex).unwrap().tolerance;
        super::row(&format!("brep-vertex-validity-{case}"),
            [gap, allowed, f64::from(gap > allowed), f64::from(check_pointers(&body, vertex).unwrap()),
                f64::from(issue.is_some()), local_after]);
    }

    let (face_body, order) = solidcore_convert::brep::to_kernel(&mut kernel,
        &super::face_loop_validation::make_face(7), true).unwrap();
    super::row("brep-vertex-validity-point-loop", [f64::from(check_pointers(&face_body, order.vertices[0]).unwrap())]);

    for case in 0..6 {
        let mut record = super::face_loop_validation::make_face(if case == 5 { 7 } else { 12 });
        let (end0, start1, end2, zones, vertex_radius) = match case {
            1 => (3e-5, 0., 0., [2e-5; 4], 0.),
            2 => (2e-5, -2e-5, 0., [1e-5; 4], 1.5e-5),
            3 => (3.1e-5, 0., 0., [1e-5; 4], 1.5e-5),
            4 => (6e-5, 0., 5e-5, [2e-5, 2e-5, 3e-6, 3e-6], 0.),
            _ => (0., 0., 0., [1e-5; 4], 0.),
        };
        for (i, edge) in record.edges.iter_mut().enumerate() {
            let Curve::Line { start, end } = &mut edge.curve else { unreachable!() };
            edge.tolerance = 2. * zones[i];
            if i == 0 { end[2] = end0; }
            if i == 1 { start[2] = start1; }
            if i == 2 { end[2] = end2; }
        }
        let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true).unwrap();
        body.vertex_mut(order.vertices[1]).unwrap().tolerance = vertex_radius;
        let (primary, mate) = face::faceuses(&body, order.faces[0]).unwrap();
        let mut row = Vec::new();
        for side in [primary.unwrap(), mate.unwrap()] {
            let use_ = eu::faceuse_loopuses(&body, side, false, None).unwrap()[usize::from(case == 5)];
            let value = loopuse::is_closed_3d(&kernel, &body, use_, true).unwrap();
            row.extend([f64::from(value.closed), value.max_gap, value.xsect_tol_3d]);
        }
        super::row(&format!("brep-loop-closure-{case}"), row);
    }
    support_side(&mut kernel);
    trim_closure(&mut kernel);
}

fn support_side(k: &mut Kernel) {
    for (case, window, domain) in [
        (0, [0., 0., 10., 10.], [0., 0., 10., 10.]),
        (1, [0., 0., 10., 10.], [-2., -2., 12., 12.]),
        (2, [2e-6, 0., 9e-6, 1.], [0., 0., 1.5e-5, 1.]),
        (3, [7.5e-6, 0., 1.5e-5, 1.], [0., 0., 1.5e-5, 1.]),
    ] {
        let record = rectangle(window, domain, 1.);
        let (body, order) = solidcore_convert::brep::to_kernel(k, &record, true).unwrap();
        let (primary, mate) = face::faceuses(&body, order.faces[0]).unwrap();
        let mut row = Vec::new();
        for side in [primary.unwrap(), mate.unwrap()] {
            let lu = eu::faceuse_loopuses(&body, side, false, None).unwrap()[0];
            let check = loopuse::is_loopuse_side_in_surface(k, &body, lu, None, None).unwrap();
            row.extend([f64::from(check.in_surface), f64::from(check.on_natural_boundary)]);
            let uses = loopuse::edgeuses(&body, lu, None, None).unwrap();
            for edge in &order.edges {
                let usage = uses.iter().find(|&&use_| eu::edge(&body, use_).unwrap() == Some(*edge)).unwrap();
                let decision = solidcore::topology::edgeuse::p2::is_edgeuse_side_in_surface(k, &body, *usage, 6, None, None).unwrap();
                row.extend([f64::from(decision.in_surface), f64::from(decision.on_natural_boundary)]);
            }
        }
        super::row(&format!("brep-loop-support-side-{case}"), row);
    }
    for authored in [true, false] {
        let mut body = create_sphere(k, Point3::ZERO, 2.).unwrap();
        let (first, other) = face::faceuses(&body, body.face_list()[0]).unwrap();
        let mut row = Vec::new();
        for side in [first.unwrap(), other.unwrap()] {
            let lu = eu::faceuse_loopuses(&body, side, false, None).unwrap()[0];
            if !authored {
                for usage in loopuse::edgeuses(&body, lu, None, None).unwrap() {
                    eu::delete_uv_trim_curve(&mut body, usage).unwrap();
                }
            }
            let result = loopuse::is_loopuse_side_in_surface(k, &body, lu, None, None).unwrap();
            row.extend([f64::from(result.in_surface), f64::from(result.on_natural_boundary)]);
        }
        super::row(&format!("brep-loop-support-side-sphere-{}", u8::from(authored)), row);
    }
}

fn trim_closure(k: &mut Kernel) {
    for (case, scale, delta, vertex) in [
        (0, 1., 0., 0.), (1, 1., 3e-5, 0.), (2, 1., 3e-5, 2.1e-5), (3, 1e-5, 1.5, 0.),
    ] {
        let mut record = rectangle([0., 0., 10., 10.], [0., 0., 10., 10.], scale);
        let Loop::Edges { edges } = &mut record.faces[0].loops[0] else { unreachable!() };
        let Curve2::Spline { points, .. } = &mut edges[0].pcurve else { unreachable!() };
        points[1][0] -= delta;
        for edge in &mut record.edges {
            edge.tolerance = 2e-5;
        }
        let (mut body, order) = solidcore_convert::brep::to_kernel(k, &record, true).unwrap();
        body.vertex_mut(order.vertices[1]).unwrap().tolerance = vertex;
        let face = body.face(order.faces[0]).unwrap();
        let support = face.surface.as_ref().unwrap().clone();
        let loop_id = face.loops[0];
        let mut reports = AssertArray::new();
        let status = check_loop(k, &mut body, &support, loop_id, 1e-7, Some(&mut reports)).unwrap();
        let issue = reports.reports().iter().find(|r| r.list_index == 3 && r.test_index == 0);
        super::row(&format!("brep-loop-trim-closure-{case}"),
            [f64::from(status), issue.map_or(0., |r| r.value), issue.map_or(0., |r| r.tol3d)]);
    }
    let mut body = create_sphere(k, Point3::ZERO, 2.).unwrap();
    let face = body.face(body.face_list()[0]).unwrap();
    let support = face.surface.as_ref().unwrap().clone();
    let loop_id = face.loops[0];
    let status = check_loop(k, &mut body, &support, loop_id, 1e-5, None).unwrap();
    super::row("brep-loop-trim-closure-poles", [f64::from(status)]);

    use solidcore::{math::Point2, nurbs::b_spline_surface::BSplineSurface, nurbs::math::{CPoint, NOW},
        surface::surface::Surface as KernelSurface};
    let knots_u = [0., 0., 0., 1., 1., 1.];
    let knots_v = [0., 0., 1., 1.];
    for (case, bump, start, end, tolerance) in [
        (0, 0., [0., 0.5], [1., 0.5], 0.0011),
        (1, 0.002, [0., 0.5], [1., 0.5], 0.0011),
        (2, 0., [0.1, 0.5], [0.9, 0.5002], 0.0011),
        (3, 0.002, [0., 0.5], [1., 0.501], 0.0015),
        (4, 0., [0.1, 0.5], [0.9, 0.5002], 0.0011),
    ] {
        let net = [(0., 0.), (0.0005, bump), (0.001, 0.)].map(|(x, z)| {
            [0., 1.].map(|y| {
                if case == 4 {
                    CPoint::weighted(solidcore::Vec3::new(x, y, z), if x == 0.0005 { 0.6 } else { 1. })
                } else {
                    CPoint::new(x, y, z, NOW)
                }
            }).to_vec()
        }).to_vec();
        let support = KernelSurface::from(BSplineSurface::from_data(2, 1, 2, 1, 5, 3, &net, &knots_u, &knots_v).unwrap());
        let a = Point2::new(start[0], start[1]);
        let b = Point2::new(end[0], end[1]);
        let pa = support.evaluate_point(k, a).unwrap();
        let pb = support.evaluate_point(k, b).unwrap();
        let result = is_loop_uv_gap_within_tolerance(k, &support, a, b, pa, pb, tolerance).unwrap();
        super::row(&format!("brep-loop-uv-bridge-{case}"), [f64::from(result)]);
    }
}

fn rectangle(window: [f64; 4], domain: [f64; 4], scale: f64) -> Brep {
    let mut record = super::face_loop_validation::make_face(12);
    let [x, y, u, v] = window;
    let map = |[s, t]: [f64; 2]| [x + (u - x) * s / 10., y + (v - y) * t / 10.];
    let world = |[s, t, z]: [f64; 3]| {
        let [a, b] = map([s, t]);
        [a * scale, b, z]
    };
    for vertex in &mut record.vertices {
        vertex.point = world(vertex.point);
    }
    for edge in &mut record.edges {
        let Curve::Line { start, end } = &mut edge.curve else { unreachable!() };
        *start = world(*start);
        *end = world(*end);
    }
    let face = &mut record.faces[0];
    let Loop::Edges { edges } = &mut face.loops[0] else { unreachable!() };
    for edge in edges {
        let Curve2::Spline { points, .. } = &mut edge.pcurve else { unreachable!() };
        for point in points {
            *point = map(*point);
        }
    }
    let [x, y, u, v] = domain;
    face.domain = [[x, u], [y, v]];
    face.surface = Surface::Spline {
        u_knots: vec![x, x, u, u],
        v_knots: vec![y, y, v, v],
        points: vec![vec![[x * scale, y, 0.], [x * scale, v, 0.]], vec![[u * scale, y, 0.], [u * scale, v, 0.]]],
    };
    record
}
