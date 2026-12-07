// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Measures analytic branch cavities and roof rims from offset/offset_executive/p2.rs.

use std::error::Error;
use solidcore::{Kernel, Vec3, boolean::api_brep::boolean_union, kernel::UpstreamFixes,
    primitive::api_primitives::{create_box, create_cone, create_cylinder}};
use solidcore_ops::{Body, Error as ShellError, session, shell, stitch::{merge_faces, open_edges}};
use solidcore_ops::history::{recorded, Made};
use super::{conical_apex_and_torus_offset::emit, sheet_thicken::emit_history};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let center = Vec3::new(12., 12., 20.);
    for name in ["thick-round", "shallow-round", "taper-round", "two-round", "mixed-cavities",
        "taper-apex", "root-collapse"]
    {
        let mut stock = create_box(&mut k, Vec3::ZERO, 44., 32., 20.)?;
        let boss = match name {
            "shallow-round" => create_cylinder(&mut k, center, 6., 1.5)?,
            "taper-round" => create_cone(&mut k, center, 7., 5., 10.)?,
            "taper-apex" => create_cone(&mut k, center, 7., 1., 10.)?,
            "root-collapse" => create_cone(&mut k, center, 2., 8., 10.)?,
            _ => create_cylinder(&mut k, center, 6., 10.)?,
        };
        stock = boolean_union(&mut k, stock, boss)?;
        if name == "two-round" || name == "mixed-cavities" {
            let added = if name == "two-round" { create_cylinder(&mut k, Vec3::new(31., 19., 20.), 5., 8.)? }
                else { create_box(&mut k, Vec3::new(25., 12., 20.), 12., 12., 8.)? };
            stock = boolean_union(&mut k, stock, added)?;
        }
        measure_shell(name, stock)?;
    }
    Ok(())
}

pub fn run_pinched() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let point_throat = 3. * (1_f64.hypot(0.5) + 0.5);
    for (name, bottom, top) in [
        ("widen-solo", 2., 8.), ("widen-gentle", 3.4, 7.4), ("widen-steep", 1.2, 9.2),
        ("widen-consumed", 1., 3.2), ("widen-with-pin", 2., 8.), ("widen-with-boss", 2., 8.),
        ("two-widen", 2., 8.), ("widen-point-throat", point_throat, point_throat + 5.),
        ("widen-shallow-base", 2., 8.), ("widen-overhang", 2., 8.),
    ] {
        let height = if name == "widen-shallow-base" { 4. } else { 20. };
        let center_x = if name == "widen-overhang" { 2.75 } else { 12. };
        let stock = create_box(&mut k, Vec3::ZERO, 44., 32., height)?;
        let boss = create_cone(&mut k, Vec3::new(center_x, 12., height), bottom, top, 10.)?;
        let mut stock = boolean_union(&mut k, stock, boss)?;
        let companion = match name {
            "widen-with-pin" => Some(create_box(&mut k, Vec3::new(29., 17., 20.), 4., 4., 8.)?),
            "widen-with-boss" => Some(create_cylinder(&mut k, Vec3::new(31., 19., 20.), 5., 8.)?),
            "two-widen" => Some(create_cone(&mut k, Vec3::new(31., 19., 20.), 2., 7.5, 10.)?),
            _ => None,
        };
        if let Some(companion) = companion {
            stock = boolean_union(&mut k, stock, companion)?;
        }
        measure_shell(name, stock)?;
    }
    Ok(())
}

fn measure_shell(name: &str, mut stock: solidcore::Brep) -> Result<(), Box<dyn Error>> {
    stock.refresh_cached_topology();
    let body = Body::from_kernel(stock);
    let (record, order) = body.to_record()?;
    println!("{name}-stock\t{}", serde_json::to_string(&record)?);
    let history = match recorded(&body, &order, Made::Offset, || shell(&body, &order, &[], -3.)) {
        Ok(history) => history,
        Err(error) => {
            eprintln!("{name}: {error:?}");
            emit(name, [0., if matches!(error, ShellError::NoRoom) { 1. } else { 2. }]);
            return Ok(());
        }
    };
    emit_history(&format!("history-{name}"), &body, &history, order.edges.len())?;
    let (_, raw_order) = body.to_record()?;
    let body = merge_faces(body, &raw_order, &[])?;
    let (record, order) = body.to_record()?;
    let mut row = vec![1., order.faces.len() as f64, order.edges.len() as f64, record.vertices.len() as f64,
        open_edges(&body)?.len() as f64, body.volume(1e-6)?, body.area(1e-6)?];
    row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
    emit(name, row);
    eprintln!("{name}: measured");
    Ok(())
}
