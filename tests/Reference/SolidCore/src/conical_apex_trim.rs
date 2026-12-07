// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes cone offsets whose new apex crosses the authored boundaries.

use std::error::Error;

use solidcore::{
    Kernel, Vec3, kernel::UpstreamFixes, primitive::api_primitives::create_cone,
    surface::surface::SurfaceKind, topology::face::p1::swap_uv,
};
use solidcore_ops::{Body, offset_surface, session, stitch::open_edges};

use super::{conical_apex_and_torus_offset::emit, trimmed_analytic_offsets::{make_sheet, make_sheet_from_paths}};

pub(super) const CASES: [(&str, f64, bool, bool, bool); 8] = [
    ("oblique", 1.2, false, false, false),
    ("oblique-swapped", 1.2, false, true, false),
    ("twice-on-one-trim", 0.54, false, false, false),
    ("opened-hole", 1.12, true, false, false),
    ("enclosed-hole", 0.75, true, false, false),
    ("upper", 1.8, false, false, true),
    ("upper-swapped", 1.8, false, true, true),
    ("split-lobes", 1.35, false, false, false),
];

pub(super) fn case_sheet(k: &mut Kernel, name: &str, cut_height: f64, with_hole: bool, swapped: bool, keep_below: bool)
    -> Result<(Body, f64), Box<dyn Error>>
{
    let (base, top) = if keep_below { (4., 2.) } else { (2., 4.) };
    let original = create_cone(k, Vec3::new(2., -3., 4.), base, top, 3.)?;
    let cone = original.face_list().iter().find_map(|&id| {
        let support = original.face(id).ok()?.surface.as_ref()?;
        matches!(support.kind(), SurfaceKind::Cone(_)).then(|| support.clone())
    }).ok_or("missing cone support")?;
    let sheet = if name == "split-lobes" {
        let boundary = [[0.14, 0.16], [0.72, 0.16], [0.72, 0.73], [0.57, 0.73],
            [0.57, 0.32], [0.29, 0.32], [0.29, 0.73], [0.14, 0.73]];
        let paths = boundary.iter().enumerate().map(|(i, &a)| {
            (vec![a, boundary[(i + 1) % boundary.len()]], vec![1.; 2])
        }).collect();
        make_sheet_from_paths(k, cone, paths, &[boundary.len()])?
    } else {
        make_sheet(k, cone, with_hole)?
    };
    let (_, order) = sheet.to_record()?;
    if swapped { swap_uv(k, &mut sheet.kernel(), order.faces[0])?; }
    let distance = (base + cut_height * (top - base) / 3.) * 13.0_f64.sqrt() / 3.;
    Ok((sheet, if swapped { distance } else { -distance }))
}

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    for (name, cut_height, with_hole, swapped, keep_below) in CASES {
        let (sheet, distance) = case_sheet(&mut k, name, cut_height, with_hole, swapped, keep_below)?;
        let (_, order) = sheet.to_record()?;
        let result = offset_surface(&sheet, &order, &[0], distance, 0.001);
        let (body, closed) = match result {
            Ok(result) => result,
            Err(error) => {
                eprintln!("{name}: {error}");
                emit(name, [-1.]);
                continue;
            }
        };
        let (record, order) = body.to_record()?;
        let mut row = vec![order.faces.len() as f64, order.edges.len() as f64, open_edges(&body)?.len() as f64,
            f64::from(closed), record.faces.iter().map(|face| face.loops.len()).sum::<usize>() as f64,
            body.area(1e-8)?, record.vertices.len() as f64];
        row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
        emit(name, row);
    }
    Ok(())
}
