// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the cone and dome shells of issue_1453_shelled_cylinder_exact_edges.rs.

use std::error::Error;
use solidcore::{Brep, Kernel, Vec3, boolean::api_brep::boolean_difference, kernel::UpstreamFixes,
    primitive::api_primitives::{create_box, create_cone, create_sphere}, query::api_queries::face_bounding_box};
use solidcore_ops::{Body, Error as ShellError, session, shell, stitch::open_edges};
use solidcore_ops::history::{recorded, Made};
use super::{conical_apex_and_torus_offset::emit, sheet_thicken::emit_history};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (name, distance, selection) in [
        ("frustum-top-inward", -1., 1), ("frustum-top-outward", 1., 1),
        ("frustum-closed-inward", -1., 0), ("frustum-both-outward", 1., 2),
    ] {
        let stock = create_cone(&mut k, Vec3::ZERO, 5., 3., 10.)?;
        observe(&k, stock, name, distance, |min, max| {
            selection > 0 && (min - 10.).abs() < 1e-9 || selection == 2 && max.abs() < 1e-9
        })?;
    }
    for (name, distance, height, open) in [
        ("dome-open-inward", -2., 0., 1), ("dome-open-outward", 2., 0., 1),
        ("dome-closed-inward", -2., 0., 0), ("dome-closed-outward", 2., 0., 0),
        ("high-cap-open-inward", -2., 8., 1), ("dome-flat-wall", -2., 0., 2),
        ("dome-no-room", -11., 0., 0),
    ] {
        let ball = create_sphere(&mut k, Vec3::ZERO, 20.)?;
        let cut = create_box(&mut k, Vec3::new(-30., -30., -30.), 60., 60., 30. + height)?;
        let stock = boolean_difference(&mut k, ball, cut)?;
        observe(&k, stock, name, distance, |min, max| {
            let is_cap = (min - height).abs() < 1e-9 && (max - height).abs() < 1e-9;
            open == 1 && is_cap || open == 2 && !is_cap
        })?;
    }
    Ok(())
}

fn observe(k: &Kernel, stock: Brep, name: &str, distance: f64, open_face: impl Fn(f64, f64) -> bool)
    -> Result<(), Box<dyn Error>>
{
    let body = Body::from_kernel(stock);
    let (_, order) = body.to_record()?;
    let mut open = Vec::new();
    {
        let input = body.kernel();
        for (index, &face) in order.faces.iter().enumerate() {
            let bounds = face_bounding_box(k, &input, face, true)?;
            if open_face(bounds.min().z, bounds.max().z) {
                open.push(index);
            }
        }
    }
    let history = match recorded(&body, &order, Made::Offset, || shell(&body, &order, &open, distance)) {
        Ok(history) => history,
        Err(error) => {
            eprintln!("{name}: {error:?}");
            emit(name, [0., if matches!(error, ShellError::NoRoom) { 1. } else { 2. }]);
            return Ok(());
        }
    };
    emit_history(&format!("history-{name}"), &body, &history, order.edges.len())?;
    let (record, order) = body.to_record()?;
    let mut row = vec![1., order.faces.len() as f64, order.edges.len() as f64, record.vertices.len() as f64,
        open_edges(&body)?.len() as f64, body.volume(1e-6)?, body.area(1e-6)?];
    row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
    emit(name, row);
    eprintln!("{name}: measured");
    Ok(())
}
