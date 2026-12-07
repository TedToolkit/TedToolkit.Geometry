use solidcore::{
    Brep, Kernel, Vec3,
    curve::{curve::Curve, from_parameters::from_parameters, line::Line},
    geom::{extent1d::Extent1d, extent2d::Extent2d, tol::USE_DEFAULT},
    primitive::api_primitives::{create_box, create_cylinder},
    query::continuity::{edge_seam_normal_angle, seam_angle_farther, seam_angle_rounding, seam_normal_angle},
    surface::{from_parameters::from_parameters as surface_from_parameters, surface::Surface},
    topology::{brep::{p3::new_brep, p4::stitch_faces, sheet::face_on}, edge},
};
use solidcore_ops::{Body, continuity::{ContinuityTolerances, G1AllAlong, SeamReport}};
use solidcore_record::brep::{Curve as CurveRecord, Surface as SurfaceRecord};

pub(super) fn run() {
    let mut k = Kernel::default();
    angles(&k);
    reports(&mut k);
}

fn angles(k: &Kernel) {
    let flat = plane([0.; 3], [1., 0., 0.]);
    let angle = 0.3_f64;
    let tilted = plane([0., 0., 0.], [angle.cos(), 0., angle.sin()]);
    let (flat, _) = support(k, &flat, [[-1., 1.], [0., 1.]]);
    let (tilted, _) = support(k, &tilted, [[-1., 1.], [0., 1.]]);
    let edge = Curve::from(Line::create_canonical(Vec3::ZERO, Vec3::Y));
    let interval = Extent1d::from_min_max(0., 1.);
    for (name, surface, sense) in [("seam-max-angle-tilted", &tilted, 1.), ("seam-max-angle-opposed", &tilted, -1.)] {
        emit_angle(name, seam_normal_angle(k, &edge, interval, [(&flat, 1.), (surface, sense)]).unwrap());
    }
    for (name, knots) in [
        ("seam-max-angle-start", [0., 0., 0.0052, 0.0061, 0.0072, 1., 1.]),
        ("seam-max-angle-end", [0., 0., 0.9928, 0.9939, 0.9948, 1., 1.]),
    ] {
        let y = &knots[1..6];
        let ridge = SurfaceRecord::Spline {
            u_knots: vec![0., 0., 1., 1.], v_knots: knots.to_vec(),
            points: vec![y.iter().map(|&y| [0., y, 0.]).collect(),
                y.iter().zip([0., 0., 0.12, 0., 0.]).map(|(&y, z)| [1., y, z]).collect()],
        };
        let (ridge, _) = support(k, &ridge, [[0., 1.], [0., 1.]]);
        emit_angle(name, seam_normal_angle(k, &edge, interval, [(&flat, 1.), (&ridge, 1.)]).unwrap());
    }
    for (name, change) in [("seam-max-angle-minimum-count", 0.502), ("seam-max-angle-insufficient", 0.506)] {
        let line = CurveRecord::Spline { knots: vec![0., 0., change, 1., 1.],
            points: vec![[0.; 3], [0., 0., 0.1], [0., 1., 0.1]] };
        let def = solidcore_convert::curve(&line).unwrap();
        let spec = from_parameters(k, &def, [0., 1.]).unwrap();
        emit_angle(name, seam_normal_angle(k, &spec.curve, spec.interval, [(&flat, 1.), (&flat, 1.)]).unwrap());
    }
    let floor = seam_angle_rounding(0.);
    super::row("seam-angle-roundoff", [0., floor, 2. * floor, 6.8e-4, 0.1, 1.5].map(seam_angle_rounding));
    super::row("seam-angle-comparison", [
        seam_angle_farther(f64::NAN, 0.1), seam_angle_farther(0.1, 0.1),
        seam_angle_farther(5e-8, 0.), seam_angle_farther(1e-7, 0.),
        seam_angle_farther(0.1 + 1e-15, 0.1), seam_angle_farther(0.1 + 1e-12, 0.1),
    ].map(flag));
}

fn reports(k: &mut Kernel) {
    let shape = create_box(k, Vec3::ZERO, 10., 6., 4.).unwrap();
    emit_angle("seam-max-angle-box", edge_seam_normal_angle(k, &shape, shape.edge_list()[0]).unwrap());
    let (body, order) = record_body(shape);
    let loose = ContinuityTolerances { gap_mm: 1e-9, angle_rad: 2., curvature_per_mm: 1e-7,
        curvature_change_per_mm2: 1e-7, curvature_change_rate_per_mm3: 1e-7 };
    let strict = ContinuityTolerances { angle_rad: 0.1, ..loose };
    let no_certificate = ContinuityTolerances { angle_rad: std::f64::consts::PI, ..loose };
    let all = body.continuity_report(&order, &[], 3, strict).unwrap();
    super::row("seam-report-box-all", [all.seams.len() as f64, all.unmeasured.len() as f64]);
    let selected = body.continuity_report(&order, &[2, 0, 2], 5, strict).unwrap();
    super::row("seam-report-box-selection", [selected.seams.len() as f64].into_iter()
        .chain(selected.seams.iter().map(|s| s.edge as f64)));
    emit_report("seam-report-box-crease", &selected.seams[0]);
    emit_report("seam-report-box-loose", &body.continuity_report(&order, &[0], 5, loose).unwrap().seams[0]);
    emit_report("seam-report-box-not-decided", &body.continuity_report(&order, &[0], 5, no_certificate).unwrap().seams[0]);
    let cylinder = create_cylinder(k, Vec3::ZERO, 3., 4.).unwrap();
    let (cylinder, cyl_order) = record_body(cylinder);
    let periodic = {
        let shape = cylinder.kernel();
        cyl_order.edges.iter().position(|&e| {
            let faces = edge::faces(&shape, e, None).unwrap();
            !faces.is_empty() && faces.iter().all(|f| *f == faces[0])
        }).unwrap()
    };
    super::row("seam-report-invalid", [
        body.continuity_report(&order, &[0], 2, strict).is_err(),
        body.continuity_report(&order, &[0], 258, strict).is_err(),
        body.continuity_report(&order, &[order.edges.len()], 3, strict).is_err(),
        body.continuity_report(&order, &[0], 3, ContinuityTolerances { gap_mm: -1., ..strict }).is_err(),
        body.continuity_report(&order, &[0], 3, ContinuityTolerances { curvature_per_mm: f64::NAN, ..strict }).is_err(),
        cylinder.continuity_report(&cyl_order, &[periodic], 3, strict).is_err(),
        edge_seam_normal_angle(k, &cylinder.kernel(), cyl_order.edges[periodic]).is_err(),
    ].map(flag));

    let mut sheet = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let (flat, flat_domain) = support(k, &plane([0.; 3], [1., 0., 0.]), [[-1., 0.], [0., 1.]]);
    face_on(k, &mut sheet, flat, &flat_domain).unwrap();
    let graph = SurfaceRecord::Spline {
        u_knots: [vec![0.; 5], vec![1.; 5]].concat(), v_knots: vec![0., 0., 1., 1.],
        points: [0., 0., 1. / 12., 7. / 24., 0.75].into_iter().enumerate().map(|(i,z)| {
            let u = i as f64 / 4.;
            vec![[u, 0., z], [u, 1., 2. * z]]
        }).collect(),
    };
    let (graph, graph_domain) = support(k, &graph, [[0., 1.], [0., 1.]]);
    face_on(k, &mut sheet, graph, &graph_domain).unwrap();
    stitch_faces(k, &mut sheet, 1e-6, None, false).unwrap();
    sheet.refresh_cached_topology();
    let (sheet, order) = record_body(sheet);
    let common = ContinuityTolerances { gap_mm: 1e-9, angle_rad: 0.01, curvature_per_mm: 3.,
        curvature_change_per_mm2: 3., curvature_change_rate_per_mm3: 30. };
    for (name, tol) in [
        ("seam-report-graph-g1", ContinuityTolerances { curvature_per_mm: 1., ..common }),
        ("seam-report-graph-g2", ContinuityTolerances { curvature_change_per_mm2: 1., ..common }),
        ("seam-report-graph-g3", ContinuityTolerances { curvature_change_rate_per_mm3: 2., ..common }),
        ("seam-report-graph-g4", common),
    ] {
        let results = sheet.continuity_report(&order, &[], 5, tol).unwrap();
        assert_eq!(results.seams.len(), 1);
        emit_report(name, &results.seams[0]);
    }
}

fn record_body(b: Brep) -> (Body, solidcore_ops::Order) {
    let body = Body::from_kernel(b);
    let (_, order) = body.to_record().unwrap();
    (body, order)
}

fn plane(origin: [f64; 3], u_axis: [f64; 3]) -> SurfaceRecord {
    SurfaceRecord::Plane { origin, u_axis, v_axis: [0., 1., 0.] }
}

fn support(k: &Kernel, record: &SurfaceRecord, domain: [[f64; 2]; 2]) -> (Surface, Extent2d) {
    let converted = solidcore_convert::surface(record).unwrap();
    surface_from_parameters(k, &converted, domain).unwrap()
}

fn flag(status: bool) -> f64 { f64::from(u8::from(status)) }

fn emit_angle(name: &str, value: Option<f64>) {
    super::row(name, value.map_or([0., 0.], |angle| [1., angle]));
}

fn emit_report(name: &str, report: &SeamReport) {
    let order = report.order_at_stations.map_or(-1., |g| g as f64);
    let g1 = match report.g1_all_along { G1AllAlong::Tangent => 1., G1AllAlong::NotTangent => 2.,
        G1AllAlong::Undecided => 3., G1AllAlong::NotDecided(_) => 0. };
    let worst = report.worst.map(|i| i as f64);
    super::row(name, [order, g1, report.stations.len() as f64].into_iter().chain(worst)
        .chain(report.stations.iter().flat_map(|s| [s.edge_fraction, s.point[1], s.gap_mm, s.normal_angle_rad,
            s.curvature_jump_per_mm, s.curvature_change_jump_per_mm2, s.curvature_change_rate_jump_per_mm3])));
}
