// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises edge-to-edge blends between independent curved face supports.

use std::error::Error;

use solidcore::{
    Brep, Kernel, Vec3,
    error::EntityRef,
    geom::{tol::USE_DEFAULT, vector2d::Vec2},
    nurbs::{b_spline_surface::{BSplineSurface, SurfParamType}, math::CPoint, srf_basic},
    surface::surface::{Surface, SurfaceKind, p2::{BlendEndType, DerivSurfDefinition}},
    topology::{
        EdgeuseId,
        brep::{p1::{create_edge_edge_blend, edges}, p3::{edit_brep, new_brep}, p8::{FaceBuildEnv, create_face_from_surface}},
        edge::edgeuse_of_face,
    },
};

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    k.fixes.keep_exact_pcurves = true;
    for (name, order, direction, ends, start, last, reversed, cubic) in [
        ("curved-g1", 1, 1, BlendEndType::NoCusp, 1., 1., false, false),
        ("curved-g2", 2, 1, BlendEndType::NoCusp, 1., 1., false, false),
        ("curved-g3", 3, 1, BlendEndType::NoCusp, 1., 1., false, false),
        ("start-cusp", 2, 1, BlendEndType::FirstCusp, 1., 1., false, false),
        ("end-cusp", 2, 1, BlendEndType::SecondCusp, 1., 1., false, false),
        ("both-cusps", 3, 1, BlendEndType::BothCusp, 1., 1., false, false),
        ("tangent-factors", 3, 1, BlendEndType::NoCusp, 0.5, 1.8, false, false),
        ("natural-tangent", 1, 1, BlendEndType::NoCusp, 0., 0., false, false),
        ("automatic-opposed", 2, 0, BlendEndType::NoCusp, 1., 1., true, false),
        ("explicit-opposed", 2, 2, BlendEndType::NoCusp, 1., 1., true, false),
        ("ruled-dampened", 0, 2, BlendEndType::BothCusp, 1., 1., false, true),
    ] {
        let (mut a, first) = sheet(&mut k, 0., [0., 0.15, 0.4, 1.2], false, cubic)?;
        let (mut b, second) = sheet(&mut k, 2., [1., 1.2, 1.75, 2.], reversed, cubic)?;
        let mut definition = DerivSurfDefinition {
            blend_end_type: ends,
            start_tan_length: start,
            end_tan_scale: if start > 0. { last / start } else { 0. },
            ..Default::default()
        };
        let result = create_edge_edge_blend(&k, order, &mut a, Some(first), Some(&mut b), Some(second),
            direction, Some(&mut definition)).map_err(|error| format!("{name}: {error}"))?;
        emit(name, &k, &result, order)?;
    }
    Ok(())
}

fn sheet(k: &mut Kernel, y: f64, z: [f64; 4], reversed: bool, cubic: bool) -> Result<(Brep, EdgeuseId), Box<dyn Error>> {
    let (degree, x, knots) = if cubic {
        (3, vec![0., 0.15, 0.32, 0.7, 1.], vec![0., 0., 0., 0., 0.1, 1., 1., 1., 1.])
    } else {
        (1, vec![0., 1.], vec![0., 0., 1., 1.])
    };
    let control = x.into_iter().map(|x| {
        z.iter().enumerate().map(|(j, &z)| CPoint::from_point(
            Vec3::new(if reversed { 1. - x } else { x }, y + j as f64 / 3., z)
        )).collect()
    }).collect();
    let net = BSplineSurface::from_nurb(srf_basic::Surface::new(
        control, degree, 3, knots, vec![0., 0., 0., 0., 1., 1., 1., 1.])?, false);
    let domain = net.natural_uv_domain();
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    let face = edit_brep(k, &mut body, |k, b, scope| {
        let key_of = scope.env.key_of;
        let this_face = |face| key_of(EntityRef::Face(face));
        let mut fenv = FaceBuildEnv { env: scope.env, marks: &mut scope.marks, this_face: &this_face };
        create_face_from_surface(k, b, Some(Surface::from(net)), &domain, &mut fenv)
    })?;
    for id in edges(&body, None)? {
        let edge = body.edge(id)?;
        let curve = edge.curve.as_ref().ok_or("missing rail curve")?;
        let p = curve.evaluate_point(k, edge.interval.evaluate(0.5))?;
        if (p.y - y).abs() < 1e-9 {
            let edge_use = edgeuse_of_face(&body, id, Some(face))?.ok_or("missing rail occurrence")?;
            return Ok((body, edge_use));
        }
    }
    Err("missing first rail".into())
}

fn emit(key: &str, k: &Kernel, surface: &Surface, order: u64) -> Result<(), Box<dyn Error>> {
    let SurfaceKind::BSpline(spline) = surface.kind() else { return Err("blend is not a spline".into()); };
    let domain = surface.natural_uv_domain_if_built();
    let chart = [domain.min().x, domain.min().y, domain.max().x, domain.max().y];
    let (du, dv) = (spline.degree(SurfParamType::U), spline.degree(SurfParamType::V));
    let mut row = vec![du as f64, dv as f64];
    row.extend(chart);
    for u in [0., 0.19, 0.41, 0.9, 1.] {
        for v in [0., 0.27, 0.65, 1.] {
            let p = surface.evaluate_point(k, domain.evaluate(u, v))?;
            row.extend([p.x, p.y, p.z]);
        }
    }
    if order > 0 {
        for v in [0., 1.] {
            for jet in surface.evaluate_directional_derivs(k, domain.evaluate(0.41, v), Vec2::new(0., 1.), order as usize, true, true)?.into_iter().skip(1) {
                row.extend([jet.x, jet.y, jet.z]);
            }
        }
    } else {
        row.push(spline.knots(SurfParamType::V, None)?.0.len() as f64);
    }
    print!("{key}");
    for number in row { print!("\t{number:.17e}"); }
    println!();
    Ok(())
}
