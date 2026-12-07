// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the closed-shell fallback in offset/thin_features.rs.

use std::error::Error;
use solidcore::{Kernel, Vec3, boolean::api_brep::boolean_union, kernel::UpstreamFixes,
    offset::{offset_executive::p2::{OffsetOptions, ShellOptions, shell_brep_simple},
        thin_features::refused_for_a_thin_feature},
    primitive::api_primitives::{create_box, create_cylinder}};
use solidcore_ops::{Body, Error as ShellError, session, shell, stitch::{merge_faces, open_edges}};
use solidcore_ops::history::{recorded, Made};
use super::{conical_apex_and_torus_offset::emit, sheet_thicken::emit_history};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (name, wall) in [("square-pin", 3.), ("round-pin", 3.), ("two-pins", 3.), ("mixed-pins", 3.),
        ("low-pad", 3.), ("no-base-room", 11.), ("thick-pin", 3.)]
    {
        let mut stock = create_box(&mut k, Vec3::ZERO, 40., 30., 20.)?;
        let feature = match name {
            "round-pin" => create_cylinder(&mut k, Vec3::new(12., 12., 20.), 2., 10.)?,
            "low-pad" => create_box(&mut k, Vec3::new(10., 8., 20.), 14., 10., 2.)?,
            "thick-pin" => create_box(&mut k, Vec3::new(8., 8., 20.), 12., 12., 10.)?,
            _ => create_box(&mut k, Vec3::new(10., 10., 20.), 4., 4., 10.)?,
        };
        stock = boolean_union(&mut k, stock, feature)?;
        if name == "two-pins" || name == "mixed-pins" {
            let second = if name == "mixed-pins" { create_cylinder(&mut k, Vec3::new(27., 17., 20.), 2., 8.)? }
                else { create_box(&mut k, Vec3::new(25., 15., 20.), 4., 4., 8.)? };
            stock = boolean_union(&mut k, stock, second)?;
        }
        stock.refresh_cached_topology();
        let direct = shell_brep_simple(&mut k, &stock, ShellOptions {
            offset: OffsetOptions { distance: -wall, extend_convex_edges: true, merge_results: true },
            create_offset_solid: true, merge_sheet_side_walls: true,
        }, &[]);
        let thin_refusal = direct.as_ref().is_err_and(refused_for_a_thin_feature);
        let body = Body::from_kernel(stock);
        let (record, order) = body.to_record()?;
        println!("{name}-stock\t{}", serde_json::to_string(&record)?);
        let history = match recorded(&body, &order, Made::Offset, || shell(&body, &order, &[], -wall)) {
            Ok(history) => history,
            Err(error) => {
                eprintln!("{name}: {error:?}");
                emit(name, [0., if matches!(error, ShellError::NoRoom) { 1. } else { 2. }, f64::from(thin_refusal)]);
                continue;
            }
        };
        emit_history(&format!("history-{name}"), &body, &history, order.edges.len())?;
        let (_, raw_order) = body.to_record()?;
        let body = merge_faces(body, &raw_order, &[])?;
        let (record, order) = body.to_record()?;
        let mut row = vec![1., order.faces.len() as f64, order.edges.len() as f64, record.vertices.len() as f64,
            open_edges(&body)?.len() as f64, body.volume(1e-7)?, body.area(1e-7)?, f64::from(thin_refusal)];
        row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
        emit(name, row);
        eprintln!("{name}: measured (thin refusal {thin_refusal})");
    }
    Ok(())
}
