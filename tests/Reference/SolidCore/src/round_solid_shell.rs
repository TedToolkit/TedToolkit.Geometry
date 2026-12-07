// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the round solid cases in issue_1453_shelled_cylinder_exact_edges.rs through Ops.

use std::error::Error;
use solidcore::{Kernel, Vec3, kernel::UpstreamFixes,
    primitive::api_primitives::{create_cylinder, create_sphere}, query::api_queries::face_bounding_box};
use solidcore_ops::{Body, Error as ShellError, session, shell, stitch::open_edges};
use solidcore_ops::history::{recorded, Made};
use super::{conical_apex_and_torus_offset::emit, sheet_thicken::emit_history};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    for (name, wall, open) in [
        ("sphere-inward", -1., &[][..]), ("sphere-outward", 1., &[]),
        ("sphere-no-room", -5., &[]), ("sphere-open", -1., &[0]),
    ] {
        let sphere = Body::from_kernel(create_sphere(&mut k, Vec3::new(2., 3., 4.), 5.)?);
        observe(name, &sphere, open, wall)?;
    }
    for (name, wall, opening) in [
        ("cylinder-inward", -1., "closed"), ("cylinder-outward", 1., "closed"),
        ("cylinder-top-inward", -1., "top"), ("cylinder-top-outward", 1., "top"),
        ("cylinder-both-inward", -1., "both"), ("cylinder-both-outward", 1., "both"),
        ("cylinder-side-inward", -1., "side"), ("cylinder-side-outward", 1., "side"),
        ("cylinder-no-room", -5., "closed"),
    ] {
        let cylinder = Body::from_kernel(create_cylinder(&mut k, Vec3::ZERO, 5., 10.)?);
        let (_, order) = cylinder.to_record()?;
        let open = {
            let held = cylinder.kernel();
            let mut open = Vec::new();
            for (index, &face) in order.faces.iter().enumerate() {
                let bounds = face_bounding_box(&k, &held, face, true)?;
                let top = (bounds.min().z - 10.).abs() < 1e-9;
                let bottom = bounds.max().z.abs() < 1e-9;
                if (top && opening == "top") || ((top || bottom) && opening == "both")
                    || (!(top || bottom) && opening == "side")
                {
                    open.push(index);
                }
            }
            open
        };
        observe(name, &cylinder, &open, wall)?;
    }
    Ok(())
}

fn observe(name: &str, body: &Body, open: &[usize], wall: f64) -> Result<(), Box<dyn Error>> {
    let (_, order) = body.to_record()?;
    let history = match recorded(body, &order, Made::Offset, || shell(body, &order, open, wall)) {
        Ok(history) => history,
        Err(error) => {
            eprintln!("{name}: {error:?}");
            emit(name, [0., match error { ShellError::NoRoom => 1., ShellError::Empty => 2., _ => 3. }]);
            return Ok(());
        }
    };
    if name.starts_with("cylinder") {
        emit_history(&format!("history-{name}"), body, &history, order.edges.len())?;
    }
    let (record, order) = body.to_record()?;
    let held = body.kernel();
    let exterior = held.infinite_region().ok_or("missing exterior region")?;
    let mut solids = 0;
    let mut voids = 0;
    for (id, region) in held.regions().iter() {
        if id != exterior {
            if region.is_void == 0 { solids += 1; } else { voids += 1; }
        }
    }
    drop(held);
    let mut row = vec![1., order.faces.len() as f64, order.edges.len() as f64, record.vertices.len() as f64,
        open_edges(body)?.len() as f64, body.volume(1e-8)?, body.area(1e-8)?, f64::from(solids), f64::from(voids)];
    row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
    emit(name, row);
    Ok(())
}
