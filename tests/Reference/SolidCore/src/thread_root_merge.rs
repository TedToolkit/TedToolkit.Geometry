// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays a_thread_s_root_merged_across_its_seam_stays_valid in solidcore-ops/src/stitch.rs.

use solidcore::{kernel::UpstreamFixes, topology::edge};
use solidcore_ops::{
    Body, CheckLevel, boolean::{BooleanOp, boolean}, make_cylinder, order::Order, session,
    stitch::merge_faces, sweep::{Curve, screw_sweep},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let pitch = 1.75;
    let (root, out) = (5.0527847146107705, 6.0875);
    let flank = 0.5973931485540923;
    let (low, high) = (-pitch - pitch / 8., -pitch + pitch / 8.);
    let corners = [
        [0., root, low], [0., out, low - flank], [0., out, high + flank], [0., root, high],
    ];
    let profile: Vec<_> = (0..4).map(|i| Curve::Line { start: corners[i], end: corners[(i + 1) % 4] }).collect();
    let cutter = screw_sweep(&profile, [0., 0., -pitch], [0., 0., 1.], pitch, 3.5, None, pitch / 1e4)?;
    let cut = boolean(make_cylinder([0.; 3], 6., 2. * pitch)?, cutter, BooleanOp::Subtract)?.ok_or("empty thread")?;
    summarize("cut", &cut)?;
    let (cut_record, record_order) = cut.to_record()?;
    println!("cut-record\t{}", serde_json::to_string(&cut_record)?);
    // Keep the meridians which would require reopening the original chart's seam.
    let (selective, selective_order) = cut.copy_with_order(&record_order)?;
    let retained: Vec<_> = (0..selective_order.edges.len()).filter(|&i| i != 36 && i != 46).collect();
    summarize("kept-crossings", &merge_faces(selective, &selective_order, &retained)?)?;
    let order = kernel_order(&cut);
    let merged = merge_faces(cut, &order, &[])?;
    summarize("merged", &merged)?;
    println!("record-export\t1\t{}", u8::from(merged.to_record().is_ok()));

    let order = kernel_order(&merged);
    let root_seams = {
        let kernel = merged.kernel();
        let mut seams = Vec::new();
        for (i, &id) in order.edges.iter().enumerate() {
            let tol = kernel.edge(id)?.tolerance;
            let points: Vec<_> = edge::vertices(&kernel, id, None)?.into_iter().flatten()
                .map(|vertex| kernel.vertex(vertex).map(|v| v.point)).collect::<solidcore::Result<_>>()?;
            let [a, b] = points.as_slice() else { continue };
            let (dx, dy) = (a.x - b.x, a.y - b.y);
            if dx * dx + dy * dy > tol * tol || points.iter().any(|p| {
                let r2 = p.x * p.x + p.y * p.y;
                r2 < (root - tol).powi(2) || r2 > (root + tol).powi(2)
            }) { continue; }
            let face_indices: Vec<_> = edge::faces(&kernel, id, None)?.iter()
                .map(|f| order.faces.iter().position(|x| x == f).ok_or("face absent from order"))
                .collect::<Result<_, _>>()?;
            let ends = if a.z < b.z { [*a, *b] } else { [*b, *a] };
            seams.push((i, face_indices, tol, ends));
        }
        seams
    };
    let mut max_gap: f64 = 0.;
    let mut max_fraction: f64 = 0.;
    for (edge, faces, tol, _) in &root_seams {
        assert_eq!(faces.len(), 2);
        for &face in faces {
            for sample in merged.edge_face_gap_samples(&order, *edge, face)? {
                let gap = sample.distance.value + sample.distance.bound;
                max_gap = max_gap.max(gap);
                max_fraction = max_fraction.max(gap / tol);
            }
        }
    }
    println!("root-seams\t{}\t{max_gap:.17e}\t{max_fraction:.17e}", root_seams.len());
    let mut endpoints: Vec<_> = root_seams.into_iter().map(|(_, _, _, endpoints)| endpoints).collect();
    endpoints.sort_by(|a, b| a[0].x.total_cmp(&b[0].x).then(a[0].z.total_cmp(&b[0].z)));
    print!("root-seam-endpoints");
    for [a, b] in endpoints {
        for value in [a.x, a.y, a.z, b.x, b.y, b.z] {
            print!("\t{value:.17e}");
        }
    }
    println!();
    Ok(())
}

fn kernel_order(body: &Body) -> Order {
    let kernel = body.kernel();
    Order { faces: kernel.face_list().to_vec(), edges: kernel.edge_list().to_vec(), vertices: kernel.vertex_list().to_vec() }
}

fn summarize(key: &str, body: &Body) -> Result<(), Box<dyn Error>> {
    let [f, e, v] = body.counts()?;
    println!("{key}\t{f}\t{e}\t{v}\t{}\t{:.17e}", u8::from(body.check(CheckLevel::All)?.is_valid()), body.volume(1e-8)?);
    Ok(())
}
