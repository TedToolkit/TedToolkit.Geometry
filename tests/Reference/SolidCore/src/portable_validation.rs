// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises solidcore-ops/src/check.rs and record_check.rs.

use solidcore::{Kernel, kernel::UpstreamFixes, math::Vec3, primitive::api_primitives::create_box};
use solidcore_ops::{Body, CheckLevel, make_box, make_cylinder, record_check, session};
use solidcore_record::brep::{Curve, Surface};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let cube = make_box([0.; 3], [2., 3., 4.])?;
    let cylinder = make_cylinder([0.; 3], 2., 3.)?;
    summarize_body("box", &cube)?;
    summarize_body("cylinder", &cylinder)?;

    let mut kernel = Kernel::default();
    for case in ["vertex-gap", "unowned-vertex"] {
        let mut body = create_box(&mut kernel, Vec3::ZERO, 2., 3., 4.)?;
        if case == "vertex-gap" {
            let vertex = body.vertex_list()[0];
            body.vertex_mut(vertex)?.point.x += 0.5;
        } else {
            body.add_vertex(Vec3::new(5., 5., 5.))?;
        }
        summarize_body(case, &Body::from_kernel(body))?;
    }

    let (box_record, _) = cube.to_record()?;
    let (cylinder_record, _) = cylinder.to_record()?;
    let mut values = Vec::new();
    for case in 0..9 {
        let mut record = if case >= 4 { cylinder_record.clone() } else { box_record.clone() };
        match case {
            0 => {}
            1 => record.shells.clear(),
            2 | 3 => {
                record.faces[0].nurbs = None;
                record.faces[0].surface = if case == 2 {
                    Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [2., 0., 0.] }
                } else {
                    Surface::PlaneThrough { origin: [0.; 3], u_point: [1., 0., 0.], v_point: [2., 0., 0.] }
                };
            }
            4 => {
                let frame = record.faces.iter_mut().find_map(|f| match &mut f.surface {
                    Surface::Cylinder { frame, .. } => Some(frame),
                    _ => None,
                }).ok_or("expected a cylindrical face")?;
                frame.x_axis = [2., 0., 0.];
            }
            5 => {
                let frame = record.edges.iter_mut().find_map(|e| match &mut e.curve {
                    Curve::Circle { frame, .. } => Some(frame),
                    _ => None,
                }).ok_or("expected a circular edge")?;
                frame.y_axis = frame.x_axis;
            }
            6..=8 => {
                let face = record.faces.iter_mut().find(|f| matches!(f.surface, Surface::Cylinder { .. }))
                    .ok_or("expected a cylindrical face")?;
                face.surface = Surface::PlacedRevolution {
                    profile: Box::new(Curve::Line { start: [2., 0., 0.], end: [2., 0., 3.] }),
                    origin: [0.; 3],
                    axis: [0., 0., if case == 7 { 2. } else { 1. }],
                    matrix: [[1., 0., 0., 0.], [0., if case == 8 { 0. } else { 1. }, 0., 0.],
                        [0., 0., 1., 0.], [0., 0., 0., 1.]],
                    forward: false,
                };
            }
            _ => unreachable!(),
        }
        let external = record_check::validate(&record).is_ok();
        let built = record_check::validate_built(&record).is_ok();
        values.extend([u8::from(record.validate().is_ok()), u8::from(external), u8::from(built)]);
    }
    emit("record-preflight", &values);
    Ok(())
}

fn summarize_body(name: &str, body: &Body) -> Result<(), Box<dyn Error>> {
    let mut values = Vec::new();
    for level in [CheckLevel::Basic, CheckLevel::Geometry, CheckLevel::All] {
        let result = body.check(level)?;
        values.extend([u8::from(result.is_valid()),
            u8::from(!result.text.contains("AssertValid skipped: ValidatePointers failed"))]);
    }
    emit(name, &values);
    Ok(())
}

fn emit(name: &str, values: &[u8]) {
    print!("{name}");
    for value in values {
        print!("\t{value}");
    }
    println!();
}
