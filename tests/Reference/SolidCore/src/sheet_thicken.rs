// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the shell construction in issue_2350_shell_offset_construction.rs through Ops.

use std::{error::Error, f64::consts::FRAC_1_SQRT_2};
use solidcore::{
    Kernel, Vec3, kernel::UpstreamFixes, nurbs::b_spline_surface::BSplineSurface,
    primitive::api_primitives::{create_cone, create_cylinder_surface, create_sphere},
    query::api_queries::face_bounding_box, surface::surface::Surface,
};
use solidcore_ops::{make_box, offset_faces, offset_surface, session, shell, stitch::open_edges, thicken, Body};
use solidcore_ops::history::{recorded, Change, FaceOrigin, History, Made};
use solidcore_ops::sweep::{planar_faces, Curve};
use super::{conical_apex_and_torus_offset::emit, freeform_face_offsets::{fit_for_record, make_natural},
    offset_singularity::net, trimmed_analytic_offsets::{make_sheet, make_sheet_from_paths}};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    let one = Surface::from(BSplineSurface::from_nurb(
        net(&[(-10., 0., 1.), (0., 10., 1.), (10., 0., 1.)], vec![0., 0., 0., 1., 1., 1.])?, false));
    let two = Surface::from(BSplineSurface::from_nurb(net(
        &[(-10., 0., 1.), (-5., 5., 1.), (5., 5., 1.), (10., 0., 1.)],
        vec![0., 0., 0., 0.5, 1., 1., 1.])?, false));
    let cylinder = Surface::from(BSplineSurface::from_nurb(net(
        &[(10., 0., 1.), (10., 10., FRAC_1_SQRT_2), (0., 10., 1.)], vec![0., 0., 0., 1., 1., 1.])?, true));
    let plane = Surface::from(BSplineSurface::from_nurb(net(
        &[(0., 0., 1.), (5., 0., 1.), (10., 0., 1.)], vec![0., 0., 0., 1., 1., 1.])?, false));
    let ring = Surface::from(create_cylinder_surface(&k, Vec3::ZERO, 5., 4.)?);
    for (name, source, distance, symmetric) in [
        ("parabola-in", one.clone(), 2., false), ("parabola-out", one.clone(), -2., false),
        ("two-spans", two, 5., false), ("symmetric", one.clone(), 2., true),
        ("rational", cylinder, 1., false), ("trimmed-hole", one.clone(), -2., false),
        ("split-plane", plane, 1., false), ("closed-ring", ring, 1., false),
    ] {
        let mut sheet = match name {
            "trimmed-hole" => make_sheet(&mut k, source, true)?,
            "split-plane" => {
                let corners = [[0., 0.], [0.4, 0.], [1., 0.], [1., 1.], [0., 1.]];
                let paths = corners.iter().zip(corners.iter().cycle().skip(1))
                    .map(|(&a, &b)| (vec![a, b], vec![1., 1.])).collect();
                make_sheet_from_paths(&mut k, source, paths, &[5])?
            }
            _ => make_natural(&mut k, source)?,
        };
        if symmetric {
            // Ops thicken expects the first offset to have a NURBS form. Make that stage explicit.
            let (_, order) = sheet.to_record()?;
            let (back, _) = offset_surface(&sheet, &order, &[0], -0.5 * distance, 1e-5)
                .map_err(|e| format!("{name} first offset: {e}"))?;
            fit_for_record(&mut k, &back).map_err(|e| format!("{name} first fit: {e}"))?;
            sheet = back;
        }
        if name == "split-plane" {
            let (_, before) = sheet.to_record()?;
            let h = recorded(&sheet, &before, Made::Offset, || thicken(&sheet, distance, false))?;
            emit_history("history-split-plane", &sheet, &h, before.edges.len())?;
        } else {
            thicken(&sheet, distance, false).map_err(|e| format!("{name} thicken: {e}"))?;
        }
        let (record, order) = sheet.to_record().map_err(|e| format!("{name} record: {e}"))?;
        let mut row = vec![order.faces.len() as f64, order.edges.len() as f64, record.vertices.len() as f64,
            open_edges(&sheet)?.len() as f64, sheet.volume(1e-8)?, sheet.area(1e-8)?];
        row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
        emit(name, row);
    }
    let sheet = make_natural(&mut k, one)?;
    emit("fold-refusal", [f64::from(thicken(&sheet, 11., false).is_err())]);
    capture_history()?;
    Ok(())
}

fn capture_history() -> Result<(), Box<dyn Error>> {
    let corners = [[0., 0., 0.], [10., 0., 0.], [10., 10., 0.], [0., 10., 0.]];
    let curves: Vec<_> = corners.iter().zip(corners.iter().cycle().skip(1))
        .map(|(&start, &end)| Curve::Line { start, end }).collect();
    for (name, symmetric) in [("history-square", false), ("history-symmetric-square", true)] {
        let sheet = planar_faces(&curves)?;
        let (_, order) = sheet.to_record()?;
        let history = recorded(&sheet, &order, Made::Offset, || thicken(&sheet, 1., symmetric))?;
        emit_history(name, &sheet, &history, order.edges.len())?;
    }
    let body = make_box([0.; 3], [10.; 3])?;
    let (_, order) = body.to_record()?;
    let mut top = None;
    for i in 0..order.faces.len() {
        if (body.face_centroid(&order, i, 1e-8)?.centroid[2] - 10.).abs() < 1e-9 {
            top = Some(i);
            break;
        }
    }
    let moved = [top.ok_or("missing top face")?];
    let history = recorded(&body, &order, Made::Local { moved: &moved }, || offset_faces(&body, &order, &moved, 2.))?;
    emit_history("history-local-box", &body, &history, order.edges.len())?;
    for (name, walls, opening) in [
        ("history-shell-box-open", -1., true),
        ("history-shell-box-closed", -1., false),
        ("history-shell-box-outward", 1., true),
    ] {
        let body = make_box([0.; 3], [10.; 3])?;
        let (_, order) = body.to_record()?;
        let mut faces = Vec::new();
        if opening {
            for i in 0..order.faces.len() {
                if (body.face_centroid(&order, i, 1e-8)?.centroid[2] - 10.).abs() < 1e-9 {
                    faces.push(i);
                }
            }
        }
        let history = recorded(&body, &order, Made::Offset, || shell(&body, &order, &faces, walls))?;
        emit_history(name, &body, &history, order.edges.len())?;
    }
    for (name, walls) in [("history-shell-sphere-inward", -1.), ("history-shell-sphere-outward", 1.)] {
        let body = Body::from_kernel(create_sphere(&mut Kernel::default(), Vec3::ZERO, 5.)?);
        let (_, order) = body.to_record()?;
        let history = recorded(&body, &order, Made::Offset, || shell(&body, &order, &[], walls))?;
        emit_history(name, &body, &history, order.edges.len())?;
    }
    let mut kernel = Kernel::default();
    for (name, radius, wall, distance) in [
        ("history-local-frustum-cap", 3., false, 1.),
        ("history-local-frustum-wall", 3., true, -0.5),
        ("history-local-cylinder-wall", 5., true, 1.),
    ] {
        let body = Body::from_kernel(create_cone(&mut kernel, Vec3::ZERO, 5., radius, 10.)?);
        let (_, order) = body.to_record()?;
        let mut moved = Vec::new();
        {
            let brep = body.kernel();
            for (i, &face) in order.faces.iter().enumerate() {
                let bounds = face_bounding_box(&kernel, &brep, face, true)?;
                if (bounds.max().z - 10.).abs() < 1e-9 &&
                    (bounds.min().z - if wall { 0. } else { 10. }).abs() < 1e-9
                {
                    moved.push(i);
                }
            }
        }
        let history = recorded(&body, &order, Made::Local { moved: &moved }, || offset_faces(&body, &order, &moved, distance))?;
        emit_history(name, &body, &history, order.edges.len())?;
    }
    Ok(())
}

pub(super) fn emit_history(key: &str, body: &Body, history: &History, source_edges: usize) -> Result<(), Box<dyn Error>> {
    let kept = history.faces.iter().filter(|f| f.change == Change::Kept).count();
    let modified = history.faces.iter().filter(|f| f.change == Change::Modified).count();
    let unassigned = history.faces.iter().filter(|f| f.change == Change::Generated && f.origins.is_empty()).count();
    let origins = history.faces.iter().flat_map(|face| &face.origins);
    let copies = origins.clone().filter(|o| matches!(o, FaceOrigin::OffsetOf(_))).count();
    let walls = origins.filter(|o| matches!(o, FaceOrigin::AlongEdge(_))).count();
    let generated_edges = history.edges.iter().filter(|edges| edges.is_empty()).count();
    let mut uses = vec![0; source_edges];
    for origin in history.edges.iter().flatten() { uses[*origin] += 1; }
    uses.sort_unstable();
    let mut row = vec![body.volume(1e-8)?, history.faces.len() as f64, history.edges.len() as f64,
        kept as f64, modified as f64, copies as f64, walls as f64, unassigned as f64, generated_edges as f64];
    row.extend(uses.into_iter().map(|n| n as f64));
    emit(key, row);
    Ok(())
}
