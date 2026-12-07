// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes offsets at a cone's existing pole when its UV boundaries are not rectangular.

use std::error::Error;

use solidcore::{
    EntityRef, Kernel, Vec3, curve::curve::Curve,
    geom::{axis2_placement::Axis2Placement, tol::USE_DEFAULT},
    kernel::UpstreamFixes,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface_n_lib::p2::OrientType, crv_basic, math::CPoint},
    surface::{cone::Cone, surface::Surface},
    topology::{brep::{p3::{edit_brep, new_brep}, p7::{FaceCurvesInput, make_face_with_curves}}, face::p1::swap_uv},
};
use solidcore_ops::{Body, offset_surface, session, stitch::open_edges};

use super::conical_apex_and_torus_offset::emit;

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    for (name, upper, swapped, periodic, distance) in [
        ("lower-open", false, false, false, 0.5),
        ("upper-open", true, false, false, 0.5),
        ("lower-open-swapped", false, true, false, 0.5),
        ("lower-inset", false, false, false, -0.4),
        ("periodic-open", false, false, true, 0.5),
    ] {
        let sheet = make_sheet(&mut k, upper, periodic).map_err(|e| format!("{name} source: {e}"))?;
        let (_, order) = sheet.to_record()?;
        if swapped { swap_uv(&k, &mut sheet.kernel(), order.faces[0])?; }
        let (_, order) = sheet.to_record()?;
        let result = offset_surface(&sheet, &order, &[0], if swapped { -distance } else { distance }, 0.001);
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

fn make_sheet(k: &mut Kernel, upper: bool, periodic: bool) -> Result<Body, Box<dyn Error>> {
    let frame = Axis2Placement::new(Vec3::new(2., -3., 4.), Vec3::X, Vec3::Y);
    let (base, top) = if upper { (2., 0.) } else { (0., 2.) };
    let support = Surface::from(Cone::create_canonical(k, &frame, base, top, 3., false, false)?);
    let domain = support.natural_uv_domain_with_nurb(k)?;
    let (a, b, c, d, middle) = if periodic {
        ([0., 0.], [1., 0.], [1., 0.62], [0., 0.62], [0.52, 0.85])
    } else {
        ([0.12, 0.], [0.66, 0.], [0.72, 0.59], [0.28, 0.8], [0.49, 0.81])
    };
    let mut paths = vec![(vec![a, b], vec![1.; 2], true), (vec![b, c], vec![1.; 2], false),
        (vec![c, middle, d], vec![1., 0.85, 1.], false), (vec![d, a], vec![1.; 2], false)];
    if upper {
        paths.reverse();
        for (points, weights, _) in &mut paths {
            points.reverse();
            weights.reverse();
            for point in points { point[1] = 1. - point[1]; }
        }
    }
    let count = paths.len();
    let mut spatial = Vec::new();
    let mut parameters = Vec::new();
    for (points, weights, singular) in paths {
        let degree = points.len() - 1;
        let knots = [vec![0.; degree + 1], vec![1.; degree + 1]].concat();
        let controls = points.into_iter().zip(weights).map(|([u, v], w)| {
            let p = domain.evaluate(u, v);
            CPoint::new(p.x * w, p.y * w, 0., w)
        }).collect();
        let uv = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(controls, degree, knots)?, 2, false));
        spatial.push(if singular { None } else {
            Some(support.lift_curve(k, &domain, &uv, &uv.natural_interval(), 1e-8, false)?.curve)
        });
        parameters.push(uv);
    }
    let input = FaceCurvesInput { loops: vec![count], curves_3d: Some(spatial), uv_curves: Some(parameters),
        orientations: vec![OrientType::Same; count], ..Default::default() };
    let mut b = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    let region = b.infinite_region();
    edit_brep(k, &mut b, |k, b, scope| {
        let key_of = scope.env.key_of;
        let this_face = |face| key_of(EntityRef::Face(face));
        make_face_with_curves(k, b, region, input, support, &domain, OrientType::Same, Some(true), &this_face, scope.env)
    })?;
    Ok(Body::from_kernel(b))
}
