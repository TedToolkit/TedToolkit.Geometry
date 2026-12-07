use solidcore::{
    Brep, Kernel,
    geom::assert_array::labels::FACE_TYPE,
    math::Vec3,
    primitive::api_primitives::{create_box, create_plane},
    topology::{
        Region,
        brep::{
            SolidTest, outward_solid_failure, outward_touching_solids_failure,
            validation::{CheckLevel, check_brep},
        },
        face::p2::upward_faceuse,
    },
};

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let mut structural = Vec::new();
    for defect in 0..5 {
        let mut body = make_box(&mut kernel);
        let face = body.face_list()[0];
        let side = upward_faceuse(&body, face).unwrap().unwrap();
        match defect {
            1 => body.faceuse_mut(side).unwrap().mate = None,
            2 => {
                let loopuse = body.faceuse(side).unwrap().loopuses[0];
                body.loopuse_mut(loopuse).unwrap().loop_ = None;
            }
            3 => {
                body.add_vertex(Vec3::new(5., 5., 5.)).unwrap();
            }
            4 => {
                body.add_region_record(Region { in_brep: true, ..Region::default() }).unwrap();
            }
            _ => {}
        }
        structural.push(f64::from(check_brep(&mut kernel, &mut body, CheckLevel::Level0).is_ok_and(|r| r.is_valid())));
    }
    super::row("brep-structural-validation", structural);

    let mut verdicts = Vec::new();
    for defect in 0..6 {
        let mut body = match defect {
            1 => create_plane(&mut kernel, Vec3::ZERO, 2., 3.).unwrap(),
            4 => super::body_topology_predicates::touching_boxes(),
            _ => make_box(&mut kernel),
        };
        if defect == 2 {
            let vertex = body.vertex_list()[0];
            body.vertex_mut(vertex).unwrap().tolerance = 3000. * body.tolerance();
        }
        if defect == 3 {
            let face = body.face_list()[0];
            let side = upward_faceuse(&body, face).unwrap().unwrap();
            let mate = body.faceuse(side).unwrap().mate.unwrap();
            body.faceuse_mut(side).unwrap().orientation = body.faceuse(mate).unwrap().orientation;
        }
        if defect == 5 {
            let edge = body.edge_list()[0];
            body.edge_mut(edge).unwrap().tolerance = 1000. * body.tolerance();
        }
        verdicts.push(reason(outward_solid_failure(&mut kernel, &mut body).unwrap()));
        verdicts.push(reason(outward_touching_solids_failure(&mut kernel, &mut body).unwrap()));
    }
    super::row("brep-outward-validation", verdicts);
    run_aggregate(&mut kernel);
    run_tolerance_preflight(&mut kernel);
    run_boundary_diagnostics(&mut kernel);
}

fn run_aggregate(kernel: &mut Kernel) {
    use solidcore_record::brep::Shell;

    for case in 0..6 {
        for (index, level) in [CheckLevel::Level0, CheckLevel::Level1, CheckLevel::Level2].into_iter().enumerate() {
            let mut body = match case {
                1 => create_plane(kernel, Vec3::ZERO, 2., 3.).unwrap(),
                3 => solidcore_convert::brep::to_kernel_body(kernel, &super::face_loop_validation::make_face(11), true).unwrap(),
                4 => {
                    let mut record = super::shell_connectivity::face_pair(0);
                    let Shell::Faces { faces, .. } = &mut record.shells[0] else { unreachable!() };
                    let second = Shell::Faces { faces: vec![faces.pop().unwrap()], wires: Vec::new() };
                    record.shells.push(second);
                    record.regions[0].shells.push(1);
                    solidcore_convert::brep::to_kernel_body(kernel, &record, true).unwrap()
                }
                _ => make_box(kernel),
            };
            if case == 2 {
                let side = upward_faceuse(&body, body.face_list()[0]).unwrap().unwrap();
                body.faceuse_mut(side).unwrap().mate = None;
            }
            if case == 5 {
                let vertex = body.vertex_list()[0];
                body.vertex_mut(vertex).unwrap().point.x += 0.5;
            }
            let result = check_brep(kernel, &mut body, level).unwrap();
            let failed_face_test = |test| result.failures().any(|r| r.reporting_type == FACE_TYPE && r.test_index == test);
            super::row(&format!("brep-validation-{case}-{index}"), [
                f64::from(result.assert_valid.is_some()),
                f64::from(result.is_valid()),
                result.warnings().count() as f64,
                f64::from(failed_face_test(34)),
            ]);
        }
    }
}

fn run_tolerance_preflight(kernel: &mut Kernel) {
    for (case, radius) in [0.1, 0.9, 1.1, 1.5, 2.0].into_iter().enumerate() {
        let tolerance = 1. / 1500.;
        let mut body = create_box(kernel, Vec3::ZERO, 1., 2., 3.).unwrap();
        body.set_tolerance(tolerance);
        for face in body.face_list().to_vec() {
            body.face_mut(face).unwrap().tolerance = tolerance;
        }
        for edge in body.edge_list().to_vec() {
            body.edge_mut(edge).unwrap().tolerance = tolerance;
        }
        for vertex in body.vertex_list().to_vec() {
            body.vertex_mut(vertex).unwrap().tolerance = tolerance;
        }
        let vertex = body.vertex_list()[0];
        body.vertex_mut(vertex).unwrap().tolerance = radius;
        let report = check_brep(kernel, &mut body, CheckLevel::Level2).unwrap();
        let finding = report.pointer_reports.reports().iter().find(|r| r.test_index == 82 && !r.ok);
        super::row(&format!("brep-validation-wide-vertex-{case}"), [
            f64::from(report.assert_valid.is_some()), f64::from(report.is_valid()),
            match finding { Some(r) if r.other.is_some() => 2., Some(_) => 1., None => 0. },
            body.vertex(vertex).unwrap().tolerance,
        ]);
    }
    for (case, ratio) in [999., 1000., 1001.].into_iter().enumerate() {
        let mut body = make_box(kernel);
        let edge = body.edge_list()[0];
        body.edge_mut(edge).unwrap().tolerance = ratio * body.tolerance();
        let report = check_brep(kernel, &mut body, CheckLevel::Level0).unwrap();
        let edge_limit = report.pointer_reports.reports().iter().any(|r| r.test_index == 59 && !r.ok);
        super::row(&format!("brep-validation-wide-edge-{case}"), [
            f64::from(report.assert_valid.is_some()), f64::from(report.is_valid()), f64::from(edge_limit),
        ]);
    }
}

fn run_boundary_diagnostics(kernel: &mut Kernel) {
    use solidcore_record::brep::{Curve2, Loop};

    for (case, level) in [
        (0, CheckLevel::Level2), (6, CheckLevel::Level2), (11, CheckLevel::Level2),
        (13, CheckLevel::Level0), (13, CheckLevel::Level1), (13, CheckLevel::Level2),
        (16, CheckLevel::Level2),
    ] {
        let mut record = super::face_loop_validation::make_face(case);
        if case == 16 {
            // The aggregate also checks trim geometry. Record pcurves follow their
            // spatial edge's parameter direction, including a reversed edge use.
            let Loop::Edges { edges } = &mut record.faces[0].loops[2] else { unreachable!() };
            for edge in edges {
                let Curve2::Spline { points, .. } = &mut edge.pcurve else { unreachable!() };
                points.reverse();
            }
        }
        let mut body = solidcore_convert::brep::to_kernel_body(kernel, &record, true).unwrap();
        let report = check_brep(kernel, &mut body, level).unwrap();
        assert!(report.assert_valid.is_some(), "boundary input {case}: {:?}", report.lines());
        let failed = |test| report.failures().any(|r| r.reporting_type == FACE_TYPE && r.test_index == test);
        super::row(&format!("brep-validation-boundary-{case}-{}", level.code()), [
            f64::from(report.assert_valid.is_some()),
            f64::from(failed(32)), f64::from(failed(33)), f64::from(failed(34)),
        ]);
    }
}

fn make_box(k: &mut Kernel) -> Brep {
    create_box(k, Vec3::ZERO, 2., 3., 4.).unwrap()
}

fn reason(test: Option<SolidTest>) -> f64 {
    match test {
        None => 0.,
        Some(SolidTest::NotManifold) => 1.,
        Some(SolidTest::NotClosedSolids) => 2.,
        Some(SolidTest::PointersInvalid) => 3.,
        Some(SolidTest::Invalid) => 4.,
        Some(SolidTest::VolumeNegative) => 5.,
        Some(SolidTest::VolumeUndecided) => 6.,
        Some(_) => 7.,
    }
}
