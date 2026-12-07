// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes regular, tangent, and folded toroidal normal offsets.

use std::error::Error;

use solidcore::{
    EntityRef, Kernel, Vec3, geom::{axis2_placement::Axis2Placement, extent2d::Extent2d, tol::USE_DEFAULT},
    kernel::UpstreamFixes,
    primitive::api_primitives::{create_partial_torus, create_torus, create_torus_surface},
    surface::{surface::{Surface, SurfaceKind}, torus::{Torus, TorusOptions}},
    topology::{brep::{p3::{edit_brep, new_brep}, p8::{FaceBuildEnv, create_face_from_surface}}, face::p1::swap_uv},
};
use solidcore_ops::{Body, offset_surface, session};

use super::conical_apex_and_torus_offset::{emit, measure};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    let center = Vec3::new(2., -3., 4.);
    let tolerance = 1. / 1048576.;
    for (name, minor, distance, sector, swapped) in [
        ("ring-horn", 1., 2., false, false),
        ("ring-spindle", 1., 3., false, false),
        ("ring-spindle-swapped", 1., 3., false, true),
        ("sector-horn", 1., 2., true, false),
        ("sector-spindle", 1., 3., true, false),
        ("horn-ring", 3., -1., false, false),
        ("spindle-ring", 4., -2., false, false),
        ("below-collapse-limit", 1., -1. + tolerance * 0.5, false, false),
        ("at-collapse-limit", 1., -1. + tolerance, false, false),
    ] {
        let b = if sector { create_partial_torus(&mut k, center, 3., minor, 0., 90.)? }
            else { create_torus(&mut k, center, 3., minor)? };
        let body = Body::from_kernel(b);
        let (_, order) = body.to_record()?;
        if swapped { swap_uv(&k, &mut body.kernel(), order.faces[0])?; }
        let (_, order) = body.to_record()?;
        let (wall, shape) = {
            let q = body.kernel();
            let (index, surface) = order.faces.iter().enumerate().find_map(|(index, &id)| {
                let surface = q.face(id).ok()?.surface.as_ref()?;
                (!matches!(surface.kind(), SurfaceKind::Plane(_))).then_some((index, surface))
            }).ok_or("missing torus wall")?;
            let shape = match surface.kind() {
                SurfaceKind::Torus(torus) if !sector => (**torus).clone(),
                _ => create_torus_surface(&k, center, 3., minor)?,
            };
            (index, shape)
        };
        if minor < 3. {
            let displacement = distance * if swapped { -1. } else { 1. };
            let offset = shape.create_offset_surface(&k, displacement, tolerance)?;
            let mut row = vec![f64::from(shape.offset_collapses(displacement, tolerance))];
            if let Some(offset) = offset {
                row.extend([offset.major_radius(), offset.minor_radius()]);
                let surface = Surface::from(offset);
                let domain = surface.natural_uv_domain_with_nurb(&k)?;
                for fraction in [0., 0.25, 0.5, 0.75, 1.] {
                    let uv = if swapped { domain.evaluate(fraction, 0.) } else { domain.evaluate(0., fraction) };
                    let p = surface.evaluate_point(&k, uv)? - center;
                    row.extend([p.x, p.y, p.z]);
                }
            }
            emit(name, row);
        }
        emit(&format!("{name}-body"), [f64::from(offset_surface(&body, &order, &[wall], distance, 0.001).is_ok())]);
    }
    for (key, major_start, major_end, start, end, outward, swapped) in [
        ("outer-patch", 15., 85., 0., 60., 3., false),
        ("outer-patch-swapped", 15., 85., 0., 60., 3., true),
        ("axis-patch", 15., 85., 100., 150., 3., false),
        ("inner-regular-patch", 15., 85., 96., 108., 3., false),
        ("outer-periodic-patch", 0., 360., 0., 60., 3., false),
        ("axis-end-patch", 15., 85., 90., 120., 5., false),
        ("axis-ends-patch", 15., 85., 120., 240., 5., false),
        ("horn-patch", 15., 85., 150., 210., 2., false),
    ] {
        let frame = Axis2Placement::new(center, Vec3::X, Vec3::Y);
        let angles = Extent2d::from_bounds(major_start, start, major_end, end);
        let torus = Torus::create_canonical(&k, &frame, 3., 1., TorusOptions { swap_uv: swapped, ..Default::default() }, Some(&angles))?;
        let surface = Surface::from(torus);
        let domain = surface.natural_uv_domain_with_nurb(&k)?;
        let mut b = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
        edit_brep(&mut k, &mut b, |k, b, scope| {
            let key_of = scope.env.key_of;
            let this_face = |face| key_of(EntityRef::Face(face));
            let mut env = FaceBuildEnv { env: scope.env, marks: &mut scope.marks, this_face: &this_face };
            create_face_from_surface(k, b, Some(surface), &domain, &mut env)
        })?;
        let body = Body::from_kernel(b);
        let (_, order) = body.to_record()?;
        let distance = if swapped { -outward } else { outward };
        match offset_surface(&body, &order, &[0], distance, 0.001) {
            Ok(result) => measure(key, result, &k)?,
            Err(e) => {
                eprintln!("{key}: {e}");
                emit(key, [-1.]);
            }
        }
    }
    Ok(())
}
