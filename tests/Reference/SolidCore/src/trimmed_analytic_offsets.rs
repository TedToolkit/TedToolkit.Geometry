// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes independently offset sheets with oblique and rational UV boundaries.

use std::error::Error;

use solidcore::{
    EntityRef, Kernel, Vec3, curve::curve::Curve,
    geom::tol::USE_DEFAULT, kernel::UpstreamFixes,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface_n_lib::p2::OrientType, crv_basic, math::CPoint},
    primitive::api_primitives::{create_cone, create_torus_surface},
    surface::surface::{Surface, SurfaceKind},
    topology::{
        brep::{p3::{edit_brep, new_brep}, p8::{FaceBuildEnv, create_faces_with_curves}},
        face::p1::swap_uv,
    },
};
use solidcore_ops::{Body, offset_surface, session, stitch::open_edges};

use super::conical_apex_and_torus_offset::emit;

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    let center = Vec3::new(2., -3., 4.);
    let cone_body = create_cone(&mut k, center, 2., 4., 3.)?;
    let cone = cone_body.face_list().iter().find_map(|&id| {
        let surface = cone_body.face(id).ok()?.surface.as_ref()?;
        matches!(surface.kind(), SurfaceKind::Cone(_)).then(|| surface.clone())
    }).ok_or("missing cone support")?;
    let torus = Surface::from(create_torus_surface(&k, center, 6., 2.)?);
    for (name, support, with_hole, swapped, distance) in [
        ("cone-triangle", cone.clone(), false, false, 0.5),
        ("cone-triangle-shrink", cone, false, false, -2.6),
        ("torus-hole", torus.clone(), true, false, 0.5),
        ("torus-hole-swapped", torus, true, true, -0.5),
    ] {
        let sheet = make_sheet(&mut k, support, with_hole).map_err(|e| format!("{name} source: {e}"))?;
        let (_, order) = sheet.to_record()?;
        if swapped {
            swap_uv(&k, &mut sheet.kernel(), order.faces[0])?;
        }
        let (_, order) = sheet.to_record()?;
        let (body, closed) = offset_surface(&sheet, &order, &[0], distance, 0.001)
            .map_err(|e| format!("{name} offset: {e}"))?;
        let (record, order) = body.to_record()?;
        let mut row = vec![order.faces.len() as f64, order.edges.len() as f64, open_edges(&body)?.len() as f64,
            f64::from(closed), record.faces[0].loops.len() as f64, body.area(1e-8)?, record.vertices.len() as f64];
        row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
        emit(name, row);
    }
    Ok(())
}

pub(super) fn make_sheet(k: &mut Kernel, support: Surface, with_hole: bool) -> Result<Body, Box<dyn Error>> {
    let a = [0.12, 0.19];
    let b = [0.68, 0.22];
    let c = [0.47, 0.72];
    let mut paths = vec![(vec![a, [0.41, 0.11], b], vec![1., 0.8, 1.]),
        (vec![b, c], vec![1.; 2]), (vec![c, a], vec![1.; 2])];
    let counts = if with_hole {
        let a = [0.42, 0.32];
        let b = [0.44, 0.44];
        let c = [0.54, 0.35];
        paths.extend([(vec![a, b], vec![1.; 2]), (vec![b, c], vec![1.; 2]), (vec![c, a], vec![1.; 2])]);
        vec![3, 3]
    } else {
        vec![3]
    };
    make_sheet_from_paths(k, support, paths, &counts)
}

pub(super) fn make_sheet_from_paths(
    k: &mut Kernel,
    support: Surface,
    paths: Vec<(Vec<[f64; 2]>, Vec<f64>)>,
    counts: &[usize],
) -> Result<Body, Box<dyn Error>> {
    let domain = support.natural_uv_domain_with_nurb(k)?;
    let mut curves = Vec::new();
    for (points, weights) in paths {
        let degree = points.len() - 1;
        let knots = [vec![0.; degree + 1], vec![1.; degree + 1]].concat();
        let controls = points.into_iter().zip(weights).map(|([u, v], w)| {
            let p = domain.evaluate(u, v);
            CPoint::new(p.x * w, p.y * w, 0., w)
        }).collect();
        let uv = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(controls, degree, knots)?, 2, false));
        let lifted = support.lift_curve(k, &domain, &uv, &uv.natural_interval(), 1e-8, false)?;
        curves.push(Some(lifted.curve));
    }
    let orientations = vec![OrientType::Same; curves.len()];
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    edit_brep(k, &mut body, |k, b, scope| {
        let key_of = scope.env.key_of;
        let this_face = |id| key_of(EntityRef::Face(id));
        let mut env = FaceBuildEnv { env: scope.env, marks: &mut scope.marks, this_face: &this_face };
        create_faces_with_curves(k, b, None, counts, Some(curves), &orientations, Some(support), &mut env)
    })?;
    Ok(Body::from_kernel(body))
}
