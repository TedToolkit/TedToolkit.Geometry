// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the support moves and wall collapse of offset_faces.rs and WR-648.

use std::error::Error;
use solidcore::{Brep, Kernel, Vec3, boolean::api_brep::boolean_difference, kernel::UpstreamFixes,
    offset::offset_faces::OffsetFacesExecutive,
    primitive::api_primitives::{create_box, create_cone, create_cylinder}, query::api_queries::face_bounding_box};
use solidcore_ops::{Body, Error as MoveError, offset_faces, session, stitch::open_edges};
use super::conical_apex_and_torus_offset::emit;

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (name, distance, selection) in [
        ("box-top-out", 1.5, "top"), ("box-top-in", -1.5, "top"),
        ("box-top-right", 1., "corner"), ("box-all", -1., "all"),
        ("box-no-room", -4.5, "top"), ("box-tiny", 1e-7, "top"),
        ("box-duplicate", 1., "duplicate"), ("box-empty-selection", 1., "none"),
        ("frustum-top-out", 1., "top"), ("frustum-wall-in", -0.5, "wall"),
        ("cylinder-wall-out", 1., "wall"), ("step-close-up", 10., "low"),
        ("step-close-down", -10., "high"), ("step-partial-up", 4., "low"),
    ] {
        let stock = if name.starts_with("frustum") {
            create_cone(&mut k, Vec3::ZERO, 5., 3., 10.)?
        } else if name.starts_with("cylinder") {
            create_cylinder(&mut k, Vec3::ZERO, 5., 10.)?
        } else if name.starts_with("step") {
            stepped(&mut k)?
        } else {
            create_box(&mut k, Vec3::ZERO, 8., 6., 4.)?
        };
        let body = Body::from_kernel(stock);
        let (_, order) = body.to_record()?;
        let height = if name.starts_with("box") { 4. } else { 10. };
        let mut picked = Vec::new();
        {
            let held = body.kernel();
            for (index, &face) in order.faces.iter().enumerate() {
                let bounds = face_bounding_box(&k, &held, face, true)?;
                let top = at_height(bounds.min().z, bounds.max().z, height);
                let chosen = match selection {
                    "top" | "low" | "duplicate" => top,
                    "corner" => top || (bounds.min().x - 8.).abs() < 1e-9,
                    "all" => true,
                    "wall" => bounds.min().z.abs() < 1e-9 && (bounds.max().z - height).abs() < 1e-9,
                    "high" => at_height(bounds.min().z, bounds.max().z, 20.),
                    _ => false,
                };
                if chosen {
                    picked.push(index);
                    if selection == "duplicate" { picked.push(index); }
                }
            }
        }
        if let Err(error) = offset_faces(&body, &order, &picked, distance) {
            eprintln!("{name}: {error:?}");
            emit(name, [0., match error { MoveError::NoRoom => 1., MoveError::NoEffect => 2., MoveError::Argument => 3., _ => 4. }]);
            continue;
        }
        observe(name, &body)?;
    }
    // WR-648 also exercises the default kernel executive directly.
    let mut default_kernel = Kernel::default();
    let mut step = stepped(&mut default_kernel)?;
    let low = step.faces().ids().find(|&face| {
        face_bounding_box(&default_kernel, &step, face, true).is_ok_and(|b| at_height(b.min().z, b.max().z, 10.))
    }).ok_or("missing low step face")?;
    OffsetFacesExecutive::new().offset_faces(&mut default_kernel, &mut step, &[low], 10.)?;
    observe("step-close-up-kernel", &Body::from_kernel(step))?;
    Ok(())
}

fn at_height(min: f64, max: f64, height: f64) -> bool {
    (min - height).abs() < 1e-9 && (max - height).abs() < 1e-9
}

fn observe(name: &str, body: &Body) -> Result<(), Box<dyn Error>> {
    let (record, order) = body.to_record()?;
    let mut row = vec![1., order.faces.len() as f64, order.edges.len() as f64, record.vertices.len() as f64,
        open_edges(body)?.len() as f64, body.volume(1e-7)?, body.area(1e-7)?];
    row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
    emit(name, row);
    Ok(())
}

fn stepped(k: &mut Kernel) -> solidcore::Result<Brep> {
    let block = create_box(k, Vec3::ZERO, 40., 30., 20.)?;
    let cut = create_box(k, Vec3::new(20., -1., 10.), 21., 32., 11.)?;
    let mut body = boolean_difference(k, block, cut)?;
    body.refresh_cached_topology();
    Ok(body)
}
