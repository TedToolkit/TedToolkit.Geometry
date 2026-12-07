use solidcore::{
    Kernel,
    curve::{curve::Curve as KernelCurve, from_parameters::uv_trim},
    error::EntityRef,
    geom::{assert_array::labels::{EDGE_TYPE, EDGEUSE_TYPE}, extent1d::Extent1d, extent2d::Extent2d},
    math::{EFF_ZERO, Point3},
    nurbs::{b_spline_curve::{BSplineCurve, p3::assert_no_periodic_jump_of}, b_spline_surface_n_lib::p2::OrientType, crv_basic,
        math::{CPoint, NOW, NOZ}},
    primitive::api_primitives::create_sphere,
    topology::{brep::validation::{CheckLevel, check_brep}, edge::edge_form::assert_test_edge13,
        edgeuse::{p1 as eu1, p2::{has_dog_leg_near_pole, is_tangent_sector}, p3::{BinormalOptions, evaluate_binormal}}},
};
use solidcore_record::brep::{Curve, Curve2, Loop, Surface};

#[path = "joined_sheet_fixture.rs"]
mod joined_sheet_fixture;

pub(super) fn run() {
    let mut k = Kernel::default();
    for case in 0..8 {
        let mut rec = super::face_loop_validation::make_face(12);
        let lift = if case == 5 { 1.5e-6 } else if case == 6 { 2.5e-6 } else { 0. };
        let x = match case { 1 => 0.9e-6, 2 => 1e-6 - 0.5e-12, _ => 10. };
        if matches!(case, 1 | 2) {
            rec.vertices[1].point[0] = x;
            rec.edges[1].curve = Curve::Line { start: [x, 0., 0.], end: [10., 10., 0.] };
            let Loop::Edges { edges } = &mut rec.faces[0].loops[0] else { unreachable!() };
            for (i, points) in [[ [0., 0.], [x, 0.] ], [ [x, 0.], [10., 10.] ]].into_iter().enumerate() {
                edges[i].pcurve = Curve2::Spline { knots: vec![0., 0., 1., 1.], points: points.to_vec() };
            }
        }
        if case == 7 {
            rec.edges[0].curve = Curve::Spline { knots: vec![0., 0., 0., 1., 1., 1.],
                points: vec![[0., 0., 0.], [5., 2., 0.], [10., 0., 0.]] };
        } else {
            rec.edges[0].curve = Curve::Spline { knots: vec![0., 0., 1., 1.],
                points: vec![[0., 0., lift], [x, 0., lift]] };
        }
        let (mut b, order) = solidcore_convert::brep::to_kernel(&mut k, &rec, true).unwrap();
        let e = order.edges[0];
        b.edge_mut(e).unwrap().tolerance = 1e-6;
        b.face_mut(order.faces[0]).unwrap().tolerance = 1e-6;
        for (i, id) in order.vertices.iter().copied().take(2).enumerate() {
            let vertex = b.vertex_mut(id).unwrap();
            vertex.tolerance = 1e-6;
            if case == 3 { vertex.point.z = [2.5e-6, 1.5e-6][i]; }
            if case == 4 { vertex.point.z = [1.5e-6, 2.5e-6][i]; }
        }
        let entity = b.edge(e).unwrap();
        let curve = entity.curve.as_ref().unwrap();
        let interval = entity.interval;
        let length = curve.approximate_length(&k, &interval, 5, false).unwrap().0;
        let gap_start = curve.evaluate_point(&k, interval.min()).unwrap().distance(b.vertex(order.vertices[0]).unwrap().point);
        let gap_end = curve.evaluate_point(&k, interval.max()).unwrap().distance(b.vertex(order.vertices[1]).unwrap().point);
        let start_exceeds_zone = gap_start > entity.tolerance + b.vertex(order.vertices[0]).unwrap().tolerance;
        let end_exceeds_zone = gap_end > entity.tolerance + b.vertex(order.vertices[1]).unwrap().tolerance;
        let (on_face, face_gap) = assert_test_edge13(&k, &mut b, e).unwrap();
        let key = (EDGE_TYPE as u64) << 32 | u64::from(e.index());
        let report = check_brep(&mut k, &mut b, CheckLevel::Level0).unwrap();
        if matches!(case, 0..=2) {
            assert!(report.assert_valid.is_some(), "edge geometry case {case}: pointer validation skipped edge checks");
        }
        let fails = |test| report.reports.reports().iter().any(
            |r| r.reporting_type == EDGE_TYPE && r.reporter.is_some_and(|id| id.0 == key) && r.test_index == test && !r.ok);
        assert_eq!(fails(7), case == 1, "short edge report for case {case}");
        if !start_exceeds_zone && !end_exceeds_zone {
            assert!(!fails(16) && !fails(17));
        }
        // The nested body preflight can reject displaced vertices before the individual edge's check runs.
        super::row(&format!("brep-edge-geometry-{case}"), vec![
            f64::from(fails(2)), f64::from(fails(7)), f64::from(start_exceeds_zone), f64::from(end_exceeds_zone),
            f64::from(!on_face), length, gap_start, gap_end, face_gap,
        ]);
    }

    for case in 0..4 {
        let mut rec = super::face_loop_validation::make_face(12);
        let knots = vec![-2., -2., 12., 12.];
        rec.faces[0].surface = Surface::Spline { u_knots: knots.clone(), v_knots: knots,
            points: vec![vec![[-2., -2., 0.], [-2., 12., 0.]], vec![[12., -2., 0.], [12., 12., 0.]]] };
        let end = if case == 3 { 0.9e-6 } else { 10. };
        if case == 3 {
            rec.vertices[1].point[0] = end;
            rec.edges[1].curve = Curve::Line { start: [end, 0., 0.], end: [10., 10., 0.] };
            let Loop::Edges { edges } = &mut rec.faces[0].loops[0] else { unreachable!() };
            edges[0].pcurve = Curve2::Spline { knots: vec![0., 0., 1., 1.], points: vec![[0., 0.], [end, 0.]] };
            edges[1].pcurve = Curve2::Spline { knots: vec![0., 0., 1., 1.], points: vec![[end, 0.], [10., 10.]] };
        }
        rec.edges[0].curve = Curve::Spline { knots: vec![-1., -1., 2., 2.],
            points: vec![[-end, 0., 0.], [2. * end, 0., 0.]] };
        rec.edges[0].tolerance = 2e-6;
        let (mut b, order) = solidcore_convert::brep::to_kernel(&mut k, &rec, true).unwrap();
        let uses = &b.edge(order.edges[0]).unwrap().edgeuses;
        let eu = uses.iter().copied().find(|&use_| b.edgeuse(use_).unwrap().uv_trim_curve.is_some()).unwrap_or(uses[0]);
        let domain = match case { 1 => [-0.5, 1.5], 2 => [-1.5, 2.5], _ => [0., 1.] };
        let interval = Extent1d::from_min_max(domain[0], domain[1]);
        let c = Curve2::Spline { knots: vec![domain[0], domain[0], domain[1], domain[1]],
            points: vec![[0., 0.], [end, 0.]] };
        let mut trim = uv_trim(&solidcore_convert::curve2(&c), &interval, [1., 1.]).unwrap();
        trim.set_owner(Some(b.owner_identity(EntityRef::Edgeuse(eu))), None);
        b.edgeuse_mut(eu).unwrap().uv_trim_curve = Some(trim);
        let key = (EDGEUSE_TYPE as u64) << 32 | u64::from(eu.index());
        let report = check_brep(&mut k, &mut b, CheckLevel::Level0).unwrap();
        assert!(report.assert_valid.is_some(), "edge trim case {case}: pointer validation skipped edge-use checks");
        let values = [7, 11, 25, 26].map(|test| f64::from(report.reports.reports().iter().any(
            |r| r.reporting_type == EDGEUSE_TYPE && r.reporter.is_some_and(|id| id.0 == key) && r.test_index == test && !r.ok)));
        super::row(&format!("brep-edge-trim-{case}"), values.to_vec());
    }

    let interval = Extent1d::from_min_max(0., 1.);
    let rectangle = Extent2d::from_bounds(0., 0., 1., 1.);
    for (case, points) in [
        (0, vec![[0., 0.5], [1., 0.5]]),
        (1, vec![[0.04, 0.5], [0.96, 0.5], [0.95, 0.5]]),
        (2, vec![[0.06, 0.5], [0.94, 0.5], [0.95, 0.5]]),
    ] {
        let mut knots = vec![0.; points.len()];
        knots.extend(vec![1.; points.len()]);
        let c = Curve2::Spline { knots, points };
        let trim = uv_trim(&solidcore_convert::curve2(&c), &interval, [1., 1.]).unwrap();
        let ok = assert_no_periodic_jump_of(&trim, true, false, &rectangle).unwrap();
        super::row(&format!("brep-edge-trim-periodic-{case}"), vec![f64::from(!ok)]);
    }

    let mut rec = super::face_loop_validation::make_face(12);
    rec.edges[0].curve = Curve::Spline { knots: vec![0., 0., 0., 1., 1., 1.],
        points: vec![[0., 0., 0.], [5., 2., 0.], [10., 0., 0.]] };
    let (b, order) = solidcore_convert::brep::to_kernel(&mut k, &rec, true).unwrap();
    let natural = b.edge(order.edges[0]).unwrap().curve.as_ref().unwrap().natural_interval();
    assert_eq!((natural.min(), natural.max()), (0., 1.));
    let mut bounds = Vec::new();
    for offset in [0.5e-12, 2e-12] {
        let candidate = Extent1d::from_min_max(natural.min() - offset, natural.max());
        bounds.push(f64::from(!candidate.is_contained_by(&natural, EFF_ZERO)));
    }
    super::row("brep-edge-geometry-bounds", bounds);
    capture_pole_turns(&mut k);
    capture_radial_order(&mut k);
    capture_sector_geometry(&mut k);
}

fn capture_pole_turns(k: &mut Kernel) {
    for case in 0..7 {
        let mut sphere = create_sphere(k, Point3::ZERO, 2.).unwrap();
        let face = sphere.face_list()[0];
        let surface = sphere.face(face).unwrap().surface.as_ref().unwrap();
        let domain = surface.natural_uv_domain_with_nurb(k).unwrap();
        let e = sphere.edge_list()[0];
        let eu = sphere.edge(e).unwrap().edgeuses[0];
        let h = domain.y_length();
        let s = h.min(domain.x_length());
        let x = domain.u_min() + 0.35 * domain.x_length();
        let low = domain.v_min();
        let near = low + 0.01 * h;
        let high = domain.v_max() - 0.01 * h;
        let end = near + 0.08 * s;
        let cubic = [[x, near], [x, near + 0.04 * s], [x + 0.25 * s, near + 0.04 * s], [x + 0.25 * s, end]];
        let points = match case {
            0 => vec![[x, low + 0.15 * h], [x, near], [x + 0.15 * s, near]],
            1 => vec![[x + 0.15 * s, high], [x, high], [x, high - 0.15 * h]],
            2 => vec![[x, low + 0.2 * h], [x, low + 0.1 * h], [x + 0.15 * s, low + 0.1 * h]],
            3 => vec![[x - 0.15 * s, near + 0.02 * s], [x, near], [x + 0.15 * s, near]],
            4 => cubic.to_vec(),
            5 => vec![[x + 0.25 * s, end + 0.18 * s], [x + 0.25 * s, end + 0.12 * s],
                [x + 0.25 * s, end + 0.06 * s], cubic[3], cubic[2], cubic[1], cubic[0]],
            _ => vec![[x, low + 0.15 * h], [x, low + 0.15 * h], [x, near], [x + 0.15 * s, near]],
        };
        let knots = match case {
            4 => vec![0., 0., 0., 0., 1., 1., 1., 1.],
            5 => vec![0., 0., 0., 0., 0.5, 0.5, 0.5, 1., 1., 1., 1.],
            6 => vec![0., 0., 0., 0.5, 1., 1., 1.],
            _ => vec![0., 0., 0., 1., 1., 1.],
        };
        let degree = knots.len() - points.len() - 1;
        let polygon = points.into_iter().map(|[u, v]| CPoint::new(u, v, NOZ, NOW)).collect();
        let net = crv_basic::Curve::new(polygon, degree, knots).unwrap();
        let mut trim = KernelCurve::from(BSplineCurve::from_nurb(net, 2, false));
        trim.set_owner(Some(sphere.owner_identity(EntityRef::Edgeuse(eu))), None);
        sphere.edgeuse_mut(eu).unwrap().uv_trim_curve = Some(trim);
        let result = has_dog_leg_near_pole(k, &sphere, eu).unwrap();
        super::row(&format!("brep-edge-trim-pole-turn-{case}"), vec![
            f64::from(result.has_dog_leg), result.index.map_or(-1., |index| index as f64)]);
    }
}

fn capture_radial_order(k: &mut Kernel) {
    for (case, rays, order) in [
        (0, &[[1., 0.], [0., 1.], [-1., 0.]][..], &[0, 1, 2][..]),
        (1, &[[1., 0.], [0., 1.], [-1., 0.]][..], &[0, 2, 1][..]),
        (2, &[[1., 0.], [1., 0.], [0., 1.]][..], &[0, 1, 2][..]),
        (3, &[[1., 0.], [0., 1.]][..], &[0, 1][..]),
    ] {
        let rec = joined_sheet_fixture::joined_sheets(rays, order);
        let (mut body, ids) = solidcore_convert::brep::to_kernel(k, &rec, true).unwrap();
        let e = ids.edges[0];
        let report = check_brep(k, &mut body, CheckLevel::Level0).unwrap();
        assert!(report.assert_valid.is_some(), "radial order case {case} did not reach the edge walk");
        let key = (EDGE_TYPE as u64) << 32 | u64::from(e.index());
        let failure = report.reports.reports().iter().find(
            |r| r.reporting_type == EDGE_TYPE && r.reporter.is_some_and(|key_| key_.0 == key) && r.test_index == 9 && !r.ok);
        super::row(&format!("brep-edge-radial-order-{case}"), vec![f64::from(failure.is_some()),
            failure.map_or(0., |r| -r.value.to_radians())]);
    }
}

fn capture_sector_geometry(k: &mut Kernel) {
    let turn = |degrees: f64| {
        let angle = degrees.to_radians();
        [angle.cos(), angle.sin()]
    };
    for (case, rays) in [
        (0, vec![[1., 0.], [0., 1.]]),
        (1, vec![[1., 0.], [-1., 0.]]),
        (2, vec![[1., 0.], turn(177.)]),
        (3, vec![[1., 0.], turn(173.)]),
        (4, vec![[1., 0.], [0., 1.], [-1., 0.]]),
        (5, vec![[1., 0.], [1., 0.]]),
    ] {
        let cycle = (0..rays.len() as u32).collect::<Vec<_>>();
        let rec = joined_sheet_fixture::joined_sheets(&rays, &cycle);
        let (mut body, ids) = solidcore_convert::brep::to_kernel(k, &rec, true).unwrap();
        let e = ids.edges[0];
        let edge = body.edge(e).unwrap();
        let t = edge.interval.evaluate(0.456);
        let tolerance = edge.tolerance;
        let uses = edge.edgeuses.clone();
        let face_index = |id| ids.faces.iter().position(|&f| f == id).unwrap();
        let mut rows = Vec::new();
        for eu in uses {
            if eu1::orientation(&body, eu).unwrap() != OrientType::Same { continue; }
            let radial = eu1::radial(&body, eu).unwrap().unwrap();
            let face = face_index(eu1::face(&body, eu).unwrap().unwrap());
            let partner = face_index(eu1::face(&body, radial).unwrap().unwrap());
            let a = evaluate_binormal(k, &mut body, eu, t, true, &BinormalOptions::default()).unwrap();
            let b = evaluate_binormal(k, &mut body, radial, t, true, &BinormalOptions::default()).unwrap();
            let tangent = is_tangent_sector(k, &mut body, eu, 5., false, false).unwrap();
            let dot = a.face_normal.dot(b.face_normal);
            let triple = a.binormal.cross(b.binormal).dot(a.face_normal.cross(b.face_normal));
            let gap = a.point.distance(b.point);
            let masks = [eu1::shell(&body, eu).unwrap() != eu1::shell(&body, radial).unwrap(),
                tangent && dot <= -EFF_ZERO, !tangent && triple >= EFF_ZERO, gap >= tolerance];
            let flags = masks.into_iter().enumerate().map(|(i, failed)| (failed as u32) << i).sum::<u32>();
            rows.push((face, vec![face as f64, partner as f64, f64::from(tangent), dot, triple, gap, flags as f64]));
        }
        assert_eq!(rows.len(), rays.len());
        rows.sort_by_key(|(face, _)| *face);
        super::row(&format!("brep-edge-sector-consistency-{case}"), rows.into_iter().flat_map(|(_, row)| row));
    }
}
