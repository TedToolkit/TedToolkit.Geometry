// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays freeform sheet offsets through solidcore-ops/src/offset/surface.rs.

use std::error::Error;
use solidcore::{
    EntityRef, Kernel, geom::{attribute::AttributeStore, tol::USE_DEFAULT}, kernel::UpstreamFixes,
    nurbs::b_spline_surface::BSplineSurface, surface::surface::Surface,
    offset::offset_executive::p1::OffsetExecutive,
    topology::{brep::{p3::{edit_brep, new_brep}, p8::{FaceBuildEnv, create_face_from_surface}},
        edge::NotificationStores, loopuse::notify_ref, topology::NotifyRecords},
};
use solidcore_ops::{Body, offset_surface, session, stitch::open_edges};
use super::{conical_apex_and_torus_offset::emit, offset_singularity::net, trimmed_analytic_offsets::make_sheet};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut kernel = Kernel::default();
    let single = Surface::from(BSplineSurface::from_nurb(
        net(&[(-10., 0., 1.), (0., 10., 1.), (10., 0., 1.)], vec![0., 0., 0., 1., 1., 1.])?, false));
    let double = Surface::from(BSplineSurface::from_nurb(
        net(&[(-10., 0., 1.), (-5., 5., 1.), (5., 5., 1.), (10., 0., 1.)],
            vec![0., 0., 0., 0.5, 1., 1., 1.])?, false));
    let natural = make_natural(&mut kernel, single.clone())?;
    let two_spans = make_natural(&mut kernel, double)?;
    let trimmed = make_sheet(&mut kernel, single, true)?;
    for (name, source, distance) in [
        ("natural-inward", &natural, 2.), ("natural-outward", &natural, -2.),
        ("two-spans", &two_spans, 5.), ("trimmed-hole", &trimmed, -2.),
    ] {
        let (_, order) = source.to_record().map_err(|e| format!("{name} source: {e}"))?;
        let (made, closed) = offset_surface(source, &order, &[0], distance, 1e-5)
            .map_err(|e| format!("{name}: {e}"))?;
        fit_for_record(&mut kernel, &made).map_err(|e| format!("{name} portable fit: {e}"))?;
        let (record, order) = made.to_record().map_err(|e| format!("{name} output: {e}"))?;
        let mut row = vec![order.faces.len() as f64, order.edges.len() as f64, open_edges(&made)?.len() as f64,
            f64::from(closed), record.faces[0].loops.len() as f64, made.area(1e-8)?, record.vertices.len() as f64];
        row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
        emit(name, row);
    }
    let (_, order) = natural.to_record()?;
    emit("fold-refusal", [f64::from(offset_surface(&natural, &order, &[0], 11., 1e-5).is_err())]);
    Ok(())
}

pub(super) fn fit_for_record(k: &mut Kernel, made: &Body) -> solidcore::Result<()> {
    let mut body = made.kernel();
    OffsetExecutive::replace_implicit_offsets(k, &mut body, 1e-6, &mut NotificationStores {
        records: &mut NotifyRecords::new(), attributes: &mut AttributeStore::default(), key_of: &notify_ref,
    })
}

pub(super) fn make_natural(k: &mut Kernel, surface: Surface) -> Result<Body, Box<dyn Error>> {
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    edit_brep(k, &mut body, |k, b, scope| {
        let key_of = scope.env.key_of;
        let this_face = |id| key_of(EntityRef::Face(id));
        let mut env = FaceBuildEnv { env: scope.env, marks: &mut scope.marks, this_face: &this_face };
        create_face_from_surface(k, b, Some(surface), &domain, &mut env)
    })?;
    Ok(Body::from_kernel(body))
}
