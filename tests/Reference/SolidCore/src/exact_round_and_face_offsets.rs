// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes blend definition adoption and the offset_surface.rs Ops regressions.

use std::error::Error;
use std::collections::BTreeSet;
use solidcore::{Kernel, kernel::UpstreamFixes};
use solidcore_convert::brep::to_kernel_body;
use solidcore_ops::{Body, Order, make_box, make_cylinder, make_sphere, offset_surface, session,
    blend::{Blend, Corners, blend}, blend_definition::{adopt, definitions}, stitch::{gather, open_edges, stitch}};
use solidcore_ops::history::{recorded_into, Change, FaceOrigin, History, Made};
use solidcore_ops::sweep::{planar_faces, Curve};
use solidcore_record::brep::{Surface, blend::BlendDefinition};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    exact_round()?;

    let cube = make_box([0.; 3], [10.; 3])?;
    let (_, order) = cube.to_record()?;
    let top = cube.face_at(&order, [5., 5., 10.], 1e-6)?.ok_or("missing cube top")?;
    let side = cube.face_at(&order, [5., 0., 5.], 1e-6)?.ok_or("missing cube side")?;
    for (key, faces, distance) in [
        ("offset-top", &[top][..], 5.), ("offset-corner", &[top, side][..], 1.), ("copy-corner", &[top, side][..], 0.),
    ] {
        observe_offset(key, &cube, &order, faces, distance)?;
    }

    let cylinder = make_cylinder([3., 2., -1.], 10., 20.)?;
    let (_, cylinder_order) = cylinder.to_record()?;
    let d = 10. / 2f64.sqrt();
    let wall = cylinder.face_at(&cylinder_order, [3. + d, 2. + d, 9.], 1e-6)?.ok_or("missing cylinder wall")?;
    observe_offset("offset-cylinder", &cylinder, &cylinder_order, &[wall], 2.)?;
    let sphere = make_sphere([0.; 3], 10.)?;
    let (_, sphere_order) = sphere.to_record()?;
    let all: Vec<usize> = (0..sphere_order.faces.len()).collect();
    observe_offset("offset-sphere", &sphere, &sphere_order, &all, 2.)?;
    emit("offset-refusals", [
        offset_surface(&cube, &order, &[], 1., 0.01).is_err(),
        offset_surface(&cube, &order, &[top, top], 1., 0.01).is_err(),
        offset_surface(&cube, &order, &[6], 1., 0.01).is_err(),
        offset_surface(&cube, &order, &[top], 1., 0.).is_err(),
        offset_surface(&cylinder, &cylinder_order, &[wall], -10.5, 0.01).is_err(),
        offset_surface(&sphere, &sphere_order, &all, -10., 0.01).is_err(),
    ].map(f64::from));
    observe_split_stitch()?;
    Ok(())
}

fn observe_offset(key: &str, source: &Body, order: &Order, faces: &[usize], distance: f64) -> Result<(), Box<dyn Error>> {
    let mut closed = false;
    let (body, history) = recorded_into(source, order, Made::Offset, || {
        let (body, solid) = offset_surface(source, order, faces, distance, 0.01)?;
        closed = solid;
        Ok(body)
    })?;
    emit_history(key, &history, order.edges.len());
    measure(key, (body, closed))
}

fn observe_split_stitch() -> Result<(), Box<dyn Error>> {
    fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Curve> {
        let corners = [[x0, y0, 0.], [x1, y0, 0.], [x1, y1, 0.], [x0, y1, 0.]];
        corners.iter().zip(corners.iter().cycle().skip(1)).map(|(&start, &end)| Curve::Line { start, end }).collect()
    }
    let a = planar_faces(&rectangle(0., 0., 4., 4.))?;
    let b = planar_faces(&rectangle(4., 1., 8., 3.))?;
    let source = gather(&[&a, &b])?;
    let (_, order) = source.to_record()?;
    let (body, history) = recorded_into(&source, &order, Made::Plain, || stitch(source.copy()?, 1e-6).map(|(b, _)| b))?;
    emit_history("split-stitch", &history, order.edges.len());
    emit("split-stitch-measures", [body.area(1e-8)?, open_edges(&body)?.len() as f64]);
    Ok(())
}

fn emit_history(key: &str, history: &History, source_edge_count: usize) {
    let mut uses = vec![0; source_edge_count];
    for &edge in history.edges.iter().flatten() { uses[edge] += 1; }
    uses.sort_unstable();
    let mut row = vec![history.faces.len() as f64, history.edges.len() as f64,
        history.faces.iter().filter(|face| face.change == Change::Kept).count() as f64,
        history.faces.iter().filter(|face| face.change == Change::Split).count() as f64,
        history.faces.iter().filter(|face| face.change == Change::Merged).count() as f64,
        history.faces.iter().flat_map(|face| &face.origins).filter(|o| matches!(o, FaceOrigin::Face(_))).count() as f64,
        history.faces.iter().flat_map(|face| &face.origins).filter(|o| matches!(o, FaceOrigin::OffsetOf(_))).count() as f64,
        history.faces.iter().flat_map(|face| &face.origins).collect::<BTreeSet<_>>().len() as f64,
        history.faces.iter().filter(|face| face.origins.is_empty()).count() as f64,
        history.edges.iter().filter(|origins| origins.is_empty()).count() as f64,
        history.edges.iter().filter(|origins| origins.len() > 1).count() as f64];
    row.extend(uses.into_iter().map(|count| count as f64));
    emit(&format!("history-{key}"), row);
}

fn exact_round() -> Result<(), Box<dyn Error>> {
    let mut rounded = None;
    for edge in 0..3 {
        let puck = make_cylinder([0.; 3], 10., 8.)?;
        if blend(&puck, Blend::Round, &[edge], &[2.5], &[], Corners::Filled).is_ok() {
            rounded = Some(puck.to_record()?.0);
            break;
        }
    }
    let mut record = rounded.ok_or("missing rounded cylinder")?;
    let (index, definition) = record.faces.iter().enumerate().find_map(|(index, face)| match &face.surface {
        Surface::Blend { definition } if matches!(&**definition, BlendDefinition::ExactRound(_)) => Some((index, definition.clone())),
        _ => None,
    }).ok_or("missing exact rim definition")?;
    record.faces[index].surface = record.faces[index].nurbs.take().ok_or("missing exact round form")?;
    let mut k = Kernel::default();
    let mut body = to_kernel_body(&mut k, &record, true)?;
    let count = body.face_list().len();
    let missing = definitions(&k, &body)?[index].is_none();
    adopt(&k, &mut body, &[(index, &definition)])?;
    let extracted = definitions(&k, &body)?;
    let matching = matches!(extracted[index], Some(BlendDefinition::ExactRound(_)));
    let others = extracted.iter().filter(|v| v.is_some()).count();

    let Surface::RationalSpline { homogeneous, .. } = &mut record.faces[index].surface else {
        return Err("missing rational face form".into());
    };
    homogeneous[2][1][0] += 0.3;
    let mut bent = to_kernel_body(&mut k, &record, true)?;
    let refuses_bent = adopt(&k, &mut bent, &[(index, &definition)]).is_err();
    let refuses_index = adopt(&k, &mut body, &[(count, &definition)]).is_err();
    emit("exact-adopt", [count as f64, f64::from(missing), f64::from(matching), others as f64,
        f64::from(refuses_bent), f64::from(refuses_index)]);
    Ok(())
}

fn measure(key: &str, (body, closed): (Body, bool)) -> Result<(), Box<dyn Error>> {
    let (_, order) = body.to_record()?;
    let (lo, hi) = body.bounds()?;
    let volume = if closed { body.volume(1e-8)? } else { 0. };
    emit(key, [order.faces.len() as f64, order.edges.len() as f64, open_edges(&body)?.len() as f64,
        f64::from(closed), body.area(1e-8)?, volume, lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]]);
    Ok(())
}

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
