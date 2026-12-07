// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes offsets of an initially singular cone and a stereographic ball patch.

use std::{error::Error, f64::consts::FRAC_1_SQRT_2};

use solidcore::{
    EntityRef, Kernel, Vec3, geom::tol::USE_DEFAULT, kernel::UpstreamFixes,
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    primitive::api_primitives::create_cone,
    surface::{ball_patch::BallPatch, surface::{Surface, SurfaceKind}},
    topology::{
        brep::{p3::{edit_brep, new_brep}, p8::{FaceBuildEnv, create_face_from_surface}},
    },
};
use solidcore_ops::{Body, offset_surface, session};

use super::conical_apex_and_torus_offset::{emit, measure};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    let center = Vec3::new(2., -3., 4.);
    for (name, base, top, distance) in [
        ("start-inward", 0., 2., -0.5), ("end-inward", 2., 0., -0.5),
        ("start-outward", 0., 2., 0.5), ("end-outward", 2., 0., 0.5),
    ] {
        let body = Body::from_kernel(create_cone(&mut k, center, base, top, 3.)?);
        let (_, order) = body.to_record()?;
        let r = FRAC_1_SQRT_2;
        let wall = body.face_at(&order, [center.x + r, center.y + r, center.z + 1.5], 1e-6)?
            .ok_or("missing source cone")?;
        let sheet = offset_surface(&body, &order, &[wall], distance, 0.001);
        let b = body.kernel();
        let support = b.face(order.faces[wall])?.surface.as_ref().ok_or("missing cone support")?;
        let SurfaceKind::Cone(cone) = support.kind() else { return Err("expected a cone".into()) };
        let offset = cone.create_offset_surface(&k, distance, 1e-6)?.ok_or("missing offset cone")?;
        let support = Surface::from(offset);
        let domain = support.natural_uv_domain_with_nurb(&k)?;
        let mut row = vec![f64::from(sheet.is_ok()), domain.min().x, domain.min().y, domain.max().x, domain.max().y];
        for v in [0., 0.4, 1.] {
            let point = support.evaluate_point(&k, domain.evaluate(0., v))?;
            row.extend([point.x, point.y, point.z]);
        }
        emit(name, row);
        if let Ok(sheet) = sheet {
            measure(&format!("{name}-sheet"), sheet, &k)?;
        } else {
            emit(&format!("{name}-sheet"), [-1.]);
        }
    }
    for (name, reverse) in [("ball-outward", false), ("ball-inward", true)] {
        let body = ball_sheet(&mut k, center, reverse)?;
        let (_, order) = body.to_record()?;
        measure(name, offset_surface(&body, &order, &[0], 0.5, 0.001)?, &k)?;
        if reverse {
            emit("ball-collapse", [f64::from(offset_surface(&body, &order, &[0], 2., 0.001).is_err())]);
        }
    }
    Ok(())
}

fn ball_sheet(k: &mut Kernel, center: Vec3, reverse: bool) -> Result<Body, Box<dyn Error>> {
    // The inverse stereographic map has Cartesian numerator (1 - s² - t², 2s, 2t)
    // and weight 1 + s² + t². Express both in the tensor quadratic Bernstein basis.
    let mut controls: Vec<Vec<_>> = (0..3).map(|i| (0..3).map(|j| {
        let q = 0.36 * f64::from(i == 2) + 0.16 * f64::from(j == 2);
        let w = 1. + q;
        let p = center * w + Vec3::new(1. - q, 0.6 * f64::from(i), 0.4 * f64::from(j)) * 2.;
        CPoint::new(p.x, p.y, p.z, w)
    }).collect()).collect();
    if reverse { controls.reverse(); }
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let net = BSplineSurface::from_nurb(srf_basic::Surface::new(controls, 2, 2, knots.clone(), knots)?, false);
    let domain = net.natural_uv_domain();
    let patch = BallPatch::create_certified(&net, center, 2.)?;
    let mut b = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    edit_brep(k, &mut b, |k, b, scope| {
        let key_of = scope.env.key_of;
        let this_face = |face| key_of(EntityRef::Face(face));
        let mut env = FaceBuildEnv { env: scope.env, marks: &mut scope.marks, this_face: &this_face };
        create_face_from_surface(k, b, Some(Surface::from(patch)), &domain, &mut env)
    })?;
    Ok(Body::from_kernel(b))
}
