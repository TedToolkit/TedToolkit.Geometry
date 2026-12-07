// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the split block moves of wr_530_local_operation_step_walls.rs through Ops.

use std::error::Error;
use solidcore::{Brep, Kernel, Vec3, boolean::{api_brep::boolean_with_options, merge::MergeOptions},
    curve::curve::Curve, geom::a_object::BooleanOperation, kernel::UpstreamFixes,
    primitive::{api_curves::create_ellipse, api_primitives::{create_box, create_cylinder}},
    query::api_queries::face_bounding_box, sweep::api_brep::create_linear_sweep};
use solidcore_ops::{Body, Error as MoveError, offset_faces, session, stitch::{merge_faces, open_edges}};
use solidcore_ops::history::{recorded, recorded_into, FaceOrigin, History, Made};
use super::{conical_apex_and_torus_offset::emit, sheet_thicken::emit_history};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    for (name, shift, p) in [
        ("left-up", 1., "left"), ("left-down", -1., "left"), ("right-up", 1., "right"),
        ("small-left-up", 2., "left"), ("interior-up", 1.5, "interior"),
        ("interior-down", -1.5, "interior"), ("adjacent-up", 1., "adjacent"),
        ("disjoint-down", -1., "disjoint"), ("both-up", 1., "both"), ("through-floor", -25., "left"),
    ] {
        let (w, d, h, x) = if name == "small-left-up" { (40., 30., 10., 20.) } else { (60., 40., 20., 30.) };
        let mut stock = create_box(&mut k, Vec3::ZERO, w, d, h)?;
        if p == "interior" {
            let cutter = create_box(&mut k, Vec3::new(15., 10., h / 2.), 30., 20., h)?;
            stock = imprint(&mut k, stock, cutter)?;
        } else {
            for split in if p == "adjacent" || p == "disjoint" { vec![20., 40.] } else { vec![x] } {
                let cutter = create_box(&mut k, Vec3::new(split, -1., h / 2.), w, d + 2., h)?;
                stock = imprint(&mut k, stock, cutter)?;
            }
        }
        let body = Body::from_kernel(stock);
        let for_cleanup = Body::from_kernel(body.kernel().clone_standing_for_self()?);
        let (original, order) = body.to_record()?;
        let mut selected = Vec::new();
        let mut tops = 0;
        {
            let held = body.kernel();
            for (i, &face) in order.faces.iter().enumerate() {
                let b = face_bounding_box(&k, &held, face, true)?;
                if (b.min().z - h).abs() > 1e-8 || (b.max().z - h).abs() > 1e-8 { continue; }
                tops += 1;
                let left = b.min().x;
                let right = b.max().x;
                if match p {
                    "left" => right <= x + 1e-8,
                    "right" => left >= x - 1e-8,
                    "interior" => left > 1e-8 && right < w - 1e-8,
                    "adjacent" => right <= 40. + 1e-8,
                    "disjoint" => right <= 20. + 1e-8 || left >= 40. - 1e-8,
                    "both" => true,
                    _ => false,
                } { selected.push(i); }
            }
        }
        let count = if matches!(p, "adjacent" | "disjoint" | "both") { 2 } else { 1 };
        if selected.len() != count || tops != (if matches!(p, "adjacent" | "disjoint") { 3 } else { 2 }) {
            return Err(format!("{name}: {tops} top faces, {} selected", selected.len()).into());
        }
        println!("{name}-stock\t{}", serde_json::to_string(&original)?);
        let history = match recorded(&body, &order, Made::Local { moved: &selected },
            || offset_faces(&body, &order, &selected, shift))
        {
            Ok(history) => history,
            Err(error) => {
                eprintln!("{name}: {error:?}");
                emit(name, [0., if matches!(error, MoveError::NoRoom) { 1. } else { 2. }]);
                continue;
            }
        };
        emit_history(&format!("history-{name}"), &body, &history, order.edges.len())?;
        let (raw_record, raw_order) = body.to_record()?;
        // Imprint divisions can survive a native move. Compare geometry after the same
        // coplanar and collinear cleanup used by the managed sweep.
        let body = merge_faces(body, &raw_order, &[])?;
        let (record, order) = body.to_record()?;
        let mut row = vec![1., order.faces.len() as f64, order.edges.len() as f64, record.vertices.len() as f64,
            open_edges(&body)?.len() as f64, body.volume(1e-7)?, body.area(1e-7)?,
            raw_order.faces.len() as f64, raw_order.edges.len() as f64, raw_record.vertices.len() as f64];
        row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
        emit(name, row);

        // Read the tags on a second result while the actual native cleanup still owns them.
        let (_, before) = for_cleanup.to_record()?;
        let (cleaned, normalized) = recorded_into(&for_cleanup, &before,
            Made::Local { moved: &selected }, || {
                offset_faces(&for_cleanup, &before, &selected, shift)?;
                let (_, moved) = for_cleanup.to_record()?;
                let work = Body::from_kernel(for_cleanup.kernel().clone_standing_for_self()
                    .map_err(|error| MoveError::Internal(error.to_string()))?);
                merge_faces(work, &moved, &[])
            })?;
        let (clean_record, _) = cleaned.to_record()?;
        println!("{name}-cleaned\t{}", serde_json::to_string(&clean_record)?);
        emit_local_origins(&format!("normalized-origins-{name}"), &normalized)?;
    }
    Ok(())
}

pub(super) fn emit_local_origins(key: &str, history: &History) -> Result<(), Box<dyn Error>> {
    let mut origins = Vec::new();
    for face in &history.faces {
        origins.push(face.origins.len() as f64);
        for origin in &face.origins {
            let FaceOrigin::Face(index) = origin else { return Err("unexpected local face role".into()); };
            origins.push(*index as f64);
        }
    }
    for edge in &history.edges {
        origins.push(edge.len() as f64);
        origins.extend(edge.iter().map(|&i| i as f64));
    }
    emit(key, origins);
    Ok(())
}

fn imprint(k: &mut Kernel, stock: Brep, cutter: Brep) -> solidcore::Result<Brep> {
    let mut result = boolean_with_options(k, stock, cutter, BooleanOperation::Imprint, MergeOptions::default())?.result;
    result.refresh_cached_topology();
    Ok(result)
}

pub fn run_circular() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    for (name, distance, two, selection) in [
        ("disk-up", 2., false, "disk"),
        ("disk-down", -2., false, "disk"),
        ("two-disks-up", 1.5, true, "disk"),
        ("two-disks-down", -1.5, true, "disk"),
        ("surround-up", 2., false, "outside"),
        ("surround-down", -2., false, "outside"),
        ("all-up", 2., false, "all"),
        ("disk-through-floor", -25., false, "disk"),
    ] {
        let stock = create_box(&mut k, Vec3::ZERO, 44., 32., 20.)?;
        let cutter = create_cylinder(&mut k, Vec3::new(12., 12., 10.), 5., 20.)?;
        let mut stock = imprint(&mut k, stock, cutter)?;
        if two {
            let cutter = create_cylinder(&mut k, Vec3::new(31., 19., 10.), 4., 20.)?;
            stock = imprint(&mut k, stock, cutter)?;
        }
        measure_profile_move(&k, name, stock, distance, two, selection)?;
    }
    Ok(())
}

pub fn run_curved_profiles() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    for (name, distance, selection) in [
        ("d-up", 2., "disk"), ("d-down", -2., "disk"), ("d-surround", -2., "outside"),
        ("ellipse-up", 2., "disk"), ("ellipse-down", -2., "disk"), ("mixed-profile-up", 1.5, "disk"),
    ] {
        let mut stock = create_box(&mut k, Vec3::ZERO, 44., 32., 20.)?;
        let mixed = name == "mixed-profile-up";
        if !name.starts_with("ellipse") {
            let cutter = super::setback_clearance::d_prism_at(&mut k, Vec3::new(12., 12., 10.), 5., 1.5, 20.)?;
            stock = imprint(&mut k, stock, cutter)?;
        }
        if mixed || name.starts_with("ellipse") {
            let origin = if mixed { Vec3::new(31., 19., 10.) } else { Vec3::new(12., 12., 10.) };
            let ellipse = Curve::from(create_ellipse(&mut k, origin, 5., 3.)?);
            let cutter = create_linear_sweep(&mut k, &[Some(&ellipse)], Vec3::Z, 20., true)?;
            stock = imprint(&mut k, stock, cutter)?;
        }
        measure_profile_move(&k, name, stock, distance, mixed, selection)?;
    }
    Ok(())
}

pub fn run_nested_profiles() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    for (name, distance, selection) in [
        ("ring-up", 2., "ring"), ("ring-down", -2., "ring"),
        ("center-up", 2., "center"), ("center-down", -2., "center"),
        ("nested-disk-up", 2., "disk"), ("surround-center-up", 2., "outside-and-center"),
        ("nested-surround-down", -2., "outside"), ("three-boundaries", 1.5, "alternate"),
    ] {
        let mut stock = create_box(&mut k, Vec3::ZERO, 44., 32., 20.)?;
        let radii: &[f64] = if selection == "alternate" { &[8., 4., 2.] } else { &[8., 4.] };
        for &radius in radii {
            let cutter = create_cylinder(&mut k, Vec3::new(15., 14., 10.), radius, 20.)?;
            stock = imprint(&mut k, stock, cutter)?;
        }
        let wanted = if matches!(selection, "disk" | "outside-and-center" | "alternate") { 2 } else { 1 };
        measure_selected_roof(&k, name, stock, distance, radii.len() + 1, wanted, |width| {
            match selection {
                "ring" => (width - 16.).abs() < 1e-8,
                "center" => width < 10.,
                "disk" => width < 20.,
                "outside-and-center" => width > 30. || width < 10.,
                "outside" => width > 30.,
                "alternate" => (width - 16.).abs() < 1e-8 || width < 6.,
                _ => false,
            }
        })?;
    }
    Ok(())
}

fn measure_profile_move(k: &Kernel, name: &str, stock: Brep, distance: f64, two: bool, selection: &str) -> Result<(), Box<dyn Error>> {
    let wanted = if two || selection == "all" { 2 } else { 1 };
    measure_selected_roof(k, name, stock, distance, if two { 3 } else { 2 }, wanted,
        |width| selection == "all" || (selection == "disk") == (width < 20.))
}

fn measure_selected_roof(k: &Kernel, name: &str, stock: Brep, distance: f64, wanted_roofs: usize,
    wanted: usize, select: impl Fn(f64) -> bool) -> Result<(), Box<dyn Error>>
{
    let body = Body::from_kernel(stock);
    let (original, order) = body.to_record()?;
    let mut selected = Vec::new();
    let mut roofs = 0;
    {
        let held = body.kernel();
        for (i, &face) in order.faces.iter().enumerate() {
            let bounds = face_bounding_box(k, &held, face, true)?;
            if (bounds.min().z - 20.).abs() > 1e-8 || (bounds.max().z - 20.).abs() > 1e-8 { continue; }
            roofs += 1;
            if select(bounds.max().x - bounds.min().x) {
                selected.push(i);
            }
        }
    }
    if roofs != wanted_roofs || selected.len() != wanted {
        return Err(format!("{name}: {roofs} roof faces, {} selected", selected.len()).into());
    }
    println!("{name}-stock\t{}", serde_json::to_string(&original)?);
    let history = match recorded(&body, &order, Made::Local { moved: &selected },
        || offset_faces(&body, &order, &selected, distance))
    {
        Ok(history) => history,
        Err(error) => {
            eprintln!("{name}: {error:?}");
            emit(name, [0., if matches!(error, MoveError::NoRoom) { 1. } else { 2. }]);
            return Ok(());
        }
    };
    emit_history(&format!("history-{name}"), &body, &history, order.edges.len())?;
    let (_, raw) = body.to_record()?;
    let body = merge_faces(body, &raw, &[])?;
    let (record, order) = body.to_record()?;
    let mut row = vec![1., order.faces.len() as f64, order.edges.len() as f64, record.vertices.len() as f64,
        open_edges(&body)?.len() as f64, body.volume(1e-7)?, body.area(1e-7)?];
    row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
    emit(name, row);
    eprintln!("{name}: measured");
    Ok(())
}
