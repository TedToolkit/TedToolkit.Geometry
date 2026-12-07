use solidcore::{
    Brep, Kernel,
    curve::{curve::Curve, line::Line},
    geom::{assert_array::AssertArray, extent1d::Extent1d},
    math::Vec3,
    topology::brep::validation::{
        CheckLevel, ValidityScope, check_brep_scoped, validate_and_update_tolerances,
    },
};

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let mut growth = Vec::new();
    for (body_zone, start, end, edge, vertex_zone) in [
        (1e-4, 0., 0., 0., 1e-4),
        (1e-4, 1.4e-4, 0., 0., 1e-4),
        (1e-4, 2e-4, 2e-4, 4e-4, 4.8e-4),
        (1e-4, 1.5e-3, 1.5e-3, 3e-3, 3.6e-3),
        (5e-7, 2e-4, 2e-4, 4e-4, 4.8e-4),
        (5e-6, 0., 0., 1e-2, 1e-4),
    ] {
        let mut body = make_body(&mut kernel, body_zone, start, end, edge, vertex_zone, None);
        let edge = body.edge_list()[0];
        let first = body.vertex_list()[0];
        let last = body.vertex_list()[1];
        let mut audit = AssertArray::new();
        let before = validate_and_update_tolerances(&mut kernel, &mut body, true, Some(&mut audit), 0).unwrap();
        let mut update = AssertArray::new();
        let after = validate_and_update_tolerances(&mut kernel, &mut body, false, Some(&mut update), 0).unwrap();
        growth.extend([
            gap_count(&audit) as f64, gap_count(&update) as f64,
            f64::from(before.violated_or_updated), f64::from(after.violated_or_updated),
            before.max_vertex_edge_gap, before.max_vertex_face_gap,
            body.vertex(first).unwrap().tolerance, body.vertex(last).unwrap().tolerance,
            body.edge(edge).unwrap().tolerance,
        ]);
    }
    super::row("brep-tolerance-growth", growth);

    let mut scopes = Vec::new();
    for (vertex_gaps, obstacle) in [
        (true, None), (true, Some(2.3e-4)), (true, Some(5e-4)),
        (false, None), (false, Some(1.9e-4)), (false, Some(4.5e-4)),
    ] {
        let (start, end, edge, vertex_zone) =
            if vertex_gaps { (1e-4, 0., 0., 1.5e-4) } else { (7.5e-5, 7.5e-5, 1.5e-4, 2e-4) };
        let mut body = make_body(&mut kernel, 1e-4, start, end, edge, vertex_zone, obstacle);
        for scope in [ValidityScope::Body, ValidityScope::Stitched] {
            let check = check_brep_scoped(&mut kernel, &mut body, CheckLevel::Level0, scope).unwrap();
            scopes.push(gap_count(&check.reports) as f64);
        }
    }
    super::row("brep-tolerance-scopes", scopes);
}

pub(super) fn make_body(k: &mut Kernel, body_zone: f64, start: f64, end: f64, edge: f64, vertex_zone: f64, obstacle: Option<f64>) -> Brep {
    let mut body = super::topology_clearance::make_body(k, true);
    body.set_tolerance(body_zone);
    body.face_mut(body.face_list()[0]).unwrap().tolerance = body_zone;
    for id in body.edge_list().to_vec() {
        body.edge_mut(id).unwrap().tolerance = 1e-4;
    }
    for id in body.vertex_list().to_vec() {
        body.vertex_mut(id).unwrap().tolerance = vertex_zone;
    }
    let first = body.vertex_list()[0];
    let last = body.vertex_list()[1];
    body.vertex_mut(first).unwrap().point.y = start;
    body.vertex_mut(last).unwrap().point.y = end;
    if edge != 0. {
        let id = body.edge_list()[0];
        let data = body.edge_mut(id).unwrap();
        let owner = data.curve.as_ref().unwrap().owner();
        let offset = Vec3::new(0., edge, 0.);
        let range = Extent1d::from_min_max(0., 1.);
        let mut curve = Curve::from(Line::create_line_segment(3, offset, offset + Vec3::Z, Some(&range)).unwrap());
        curve.set_owner(owner, None);
        data.curve = Some(curve);
    }
    if let Some(y) = obstacle {
        let (a, b) = if edge == 0. { (-0.25, 0.25) } else { (0.2, 0.8) };
        super::topology_clearance::add_wire(k, &mut body, Vec3::new(0., y, a), Vec3::new(0., y, b), body_zone);
    }
    body.use_arena_naming().unwrap();
    body
}

fn gap_count(reports: &AssertArray) -> usize {
    reports.reports().iter().filter(|r| !r.ok && r.reporting_type == 16011 && r.list_index == 2).count()
}
