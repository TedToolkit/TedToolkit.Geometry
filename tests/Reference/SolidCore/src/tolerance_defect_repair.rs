// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the record-level healing regressions in solidcore-ops/tests/heal.rs.

use crate::degenerate_span_repair::add_span;
use crate::short_edge_contraction::{Tols, hair_step_box, polyhedron};
use solidcore::kernel::UpstreamFixes;
use solidcore_ops::{Body, heal, make_box, session};
use solidcore_record::brep::Brep as Record;
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let tols = Tols { body: 1e-5, edge: 1e-3, vertex: 1e-3 };
    for case in ["hair", "gap", "cap", "cap-gap", "low", "clean", "cut", "refused-cut", "combined"] {
        let mut record = match case {
            "low" => hair_step_box(3e-4, Tols { vertex: 1e-5, ..tols }),
            "clean" => hair_step_box(3e-3, tols),
            "cap" | "cap-gap" => hair_step_box_with_cap(3e-4, tols),
            "cut" | "refused-cut" => make_box([0.; 3], [10.; 3])?.to_record()?.0,
            _ => hair_step_box(3e-4, tols),
        };
        if case.ends_with("gap") {
            let corner = record.vertices.iter_mut().find(|v| v.point == [10., 0., 0.]).ok_or("Missing corner")?;
            corner.point[2] = 2e-4;
        }
        if matches!(case, "combined" | "cut" | "refused-cut") {
            let index = add_span(&mut record, if case == "refused-cut" { "movement" } else { "repair" })?;
            if case == "refused-cut" {
                record.edges[index].tolerance = 1e-8;
                record.tolerance = 1e-9;
            }
        }

        println!("{case}-record\t{}", serde_json::to_string(&record)?);
        let (body, order) = Body::from_record(&record, true)?;
        let (result, report) = heal::heal_tolerance_defects(&body, &order)?;
        if case == "cap" {
            let healed = result.as_ref().ok_or("The capped riser must heal")?;
            println!("cap-healed\t{}", serde_json::to_string(&healed.record)?);
        }
        let (output, sources) = match &result {
            Some(accepted) => (&accepted.body, accepted.face_source.clone()),
            None => (&body, (0..record.faces.len()).collect()),
        };
        let [faces, edges, vertices] = output.counts()?;
        let class = if report.refused.iter().any(|text| text.contains("off a face around it")) { 1 }
            else if report.refused.iter().any(|text| text.contains("cutting a piece of no length")) { 2 }
            else { 0 };
        let before = report.before.as_ref().map_or(-1, |check| check.failures as i64);
        let after = report.after.as_ref().map_or(-1, |check| check.failures as i64);
        let mut source_set = sources;
        source_set.sort_unstable();
        print!("{case}\t{}\t{before}\t{after}\t{}\t{}\t{}\t{}\t{:.17e}\t{}\t{class}\t{faces}\t{edges}\t{vertices}\t{:.17e}\t{:.17e}",
            u8::from(report.kept), report.cut_pieces, report.squeezed_edges, report.re_ended_edges,
            report.collapsed_faces, report.largest_bound, report.refused.len(), body.volume(1e-12)?,
            output.volume(1e-12)?);
        for source in source_set { print!("\t{source}"); }
        println!();
    }
    Ok(())
}

fn hair_step_box_with_cap(step: f64, tols: Tols) -> Record {
    let h = 10. + step;
    let d = step / 2.;
    let corners = [
        [0., 0., 0.], [10., 0., 0.], [10., 10., 0.], [0., 10., 0.],
        [0., 0., 10.], [10., 0., 10.], [10., 5., 10.], [0., 5., 10.], [0., 5., h],
        [10. - d, 5., h], [10., 10., h], [0., 10., h], [10., 5. + d, h], [10., 5., h - d],
    ];
    let cycles: [&[usize]; 9] = [
        &[0, 3, 2, 1], &[4, 5, 6, 7], &[7, 6, 13, 9, 8], &[8, 9, 12, 10, 11],
        &[0, 1, 5, 4], &[2, 3, 11, 10], &[1, 2, 10, 12, 13, 6, 5], &[0, 4, 7, 8, 11, 3], &[9, 13, 12],
    ];
    polyhedron(&corners, &cycles, tols)
}
