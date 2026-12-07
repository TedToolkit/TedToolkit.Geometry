// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the public solid draft and the cylinder and block regressions in solidcore-ops/src/offset/tests.rs.

use solidcore::{Kernel, Vec3, boolean::api_brep::boolean_difference, kernel::UpstreamFixes};
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::primitive::api_primitives::create_cylinder;
use solidcore::surface::procedural_blend::{convert::draft_to_record, record::DraftRecord};
use solidcore::surface::surface::SurfaceKind;
use solidcore::topology::{FaceId, face::p2::outer_faceuse};
use solidcore_ops::{Body, Error as OpsError, affine, make_box, make_cone, make_cylinder, offset::draft, session};
use std::error::Error;

const ZERO: [f64; 3] = [0.; 3];
const Z: [f64; 3] = [0., 0., 1.];

enum Pick { Plane(Vec3), Wall(f64) }

fn main() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let ten = 10f64.to_radians();
    let five = 5f64.to_radians();
    let box_body = || make_box(ZERO, [40., 30., 20.]);
    emit("front", box_body()?, &[Pick::Plane(-Vec3::Y)], ZERO, Z, ten, true)?;
    emit("front-and-right", box_body()?, &[Pick::Plane(-Vec3::Y), Pick::Plane(Vec3::X)], ZERO, Z, ten, true)?;
    emit("oblique", box_body()?, &[Pick::Plane(Vec3::X)], ZERO, [0., 0.6, 0.8], five, true)?;
    emit("outward", box_body()?, &[Pick::Plane(Vec3::X)], [0., 0., 2.], Z, -five, true)?;
    emit("top-refused", box_body()?, &[Pick::Plane(Vec3::Z)], ZERO, Z, ten, false)?;
    emit("pin", make_cylinder(ZERO, 5., 10.)?, &[Pick::Wall(5.)], ZERO, Z, 0.1, true)?;
    let base = [0., 0., -1600.];
    emit("needle", make_cylinder(base, 0.5, 1000.)?, &[Pick::Wall(0.5)], base, Z, 0.02f64.to_radians(), true)?;
    emit("frustum", make_cone(ZERO, 5., 3., 10.)?, &[Pick::Wall(5.)], [0., 0., 2.], Z, -five, true)?;
    emit("bore", tube()?, &[Pick::Wall(3.)], ZERO, Z, five, true)?;
    emit("both-walls", tube()?, &[Pick::Wall(3.), Pick::Wall(8.)], ZERO, Z, five, true)?;
    emit("crossed-walls", tube()?, &[Pick::Wall(3.), Pick::Wall(8.)], ZERO, Z, 0.3, false)?;
    Ok(())
}

fn tube() -> Result<Body, Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let outer = create_cylinder(&mut k, Vec3::ZERO, 8., 10.)?;
    let inner = create_cylinder(&mut k, -Vec3::Z, 3., 12.)?;
    let mut body = boolean_difference(&mut k, outer, inner)?;
    body.refresh_cached_topology();
    Ok(Body::from_kernel(body))
}

fn pick(b: &solidcore::Brep, choice: &Pick) -> Option<FaceId> {
    b.faces().ids().find(|&id| {
        let kind = b.face(id).ok().and_then(|face| face.surface.as_ref()).map(|s| s.kind());
        match (choice, kind) {
            (Pick::Plane(direction), Some(SurfaceKind::Plane(plane))) => {
                let Some(side) = outer_faceuse(b, id).ok().flatten() else { return false; };
                let reverse = b.faceuse(side).is_ok_and(|u| u.orientation == OrientType::Opposite);
                let normal = plane.position().z_axis();
                ((if reverse { -normal } else { normal }) - *direction).length() < 1e-10
            }
            (Pick::Wall(radius), Some(SurfaceKind::Cone(cone))) => (cone.canonical().radius - radius).abs() < 1e-10,
            _ => false,
        }
    })
}

fn emit(key: &str, body: Body, picks: &[Pick], origin: [f64; 3], normal: [f64; 3], angle: f64,
    success: bool) -> Result<(), Box<dyn Error>> {
    let (record, order) = body.to_record()?;
    let selected = {
        let b = body.kernel();
        picks.iter().map(|choice| pick(&b, choice).and_then(|id| order.faces.iter().position(|&candidate| candidate == id))
            .ok_or("missing draft selection")).collect::<Result<Vec<_>, _>>()?
    };
    let native = draft(&body, &order, &selected, origin, normal, Z, angle);
    if success != native.is_ok() { return Err(format!("{key}: unexpected draft outcome {native:?}").into()); }
    println!("{key}-input\t{}", serde_json::to_string(&record)?);
    print!("{key}");
    for value in origin.into_iter().chain(normal).chain(Z).chain([angle]) { print!("\t{value:.17e}"); }
    print!("\t{}", selected.len());
    for face in selected { print!("\t{face}"); }
    match native {
        Ok(()) => {
            if !body.is_manifold_solid()? { return Err(format!("{key}: native result opened").into()); }
            let [faces, edges, vertices] = body.counts()?;
            print!("\t0\t{faces}\t{edges}\t{vertices}\t{:.17e}\t{:.17e}", body.area(1e-8)?, body.volume(1e-8)?);
            let definitions = retained(&body)?;
            println!("\t{}", definitions.len());
            println!("{key}-definitions\t{}", serde_json::to_string(&definitions)?);
            if matches!(key, "pin" | "bore") {
                let distorted = body.copy()?;
                let nonuniform = [[1., 0., 0., 0.], [0., 2., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]];
                let copy_count = retained(&distorted)?.len();
                let nonuniform_ok = distorted.transform(&nonuniform).is_ok();
                let nonuniform_count = retained(&distorted)?.len();
                let mirrored = body.copy()?;
                let mirror_ok = mirrored.transform(&affine::reflection(ZERO, [1., 0., 0.])?).is_ok();
                let mirror_count = retained(&mirrored)?.len();
                println!("{key}-affine\t{copy_count}\t{}\t{nonuniform_count}\t{}\t{mirror_count}", u8::from(nonuniform_ok), u8::from(mirror_ok));
                let motion = affine::then(&affine::scaling(ZERO, 2.)?, &affine::rotation([1., 2., 3.], [0., 0.6, 0.8], 0.7)?)?;
                body.transform(&motion)?;
                let moved = retained(&body)?;
                println!("{key}-moved-definitions\t{}", serde_json::to_string(&moved)?);
            }
        }
        Err(error) => {
            if body.to_record()?.0 != record { return Err(format!("{key}: native refusal changed the source").into()); }
            println!("\t{}", match error { OpsError::Argument => 1, OpsError::Unsupported(_) => 2, _ => 3 });
        }
    }
    Ok(())
}

fn retained(body: &Body) -> Result<Vec<DraftRecord>, Box<dyn Error>> {
    let k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let held = body.kernel();
    let mut definitions = Vec::new();
    for (_, face) in held.faces().iter() {
        let Some(surface) = face.surface.as_ref() else { continue; };
        let Some(blend) = surface.procedural_blend() else { continue; };
        if blend.draft().is_some() {
            if blend.recertify(&k)? != 0.0 { return Err("unexpected draft bound".into()); }
            definitions.push(draft_to_record(&k, surface)?);
        }
    }
    Ok(definitions)
}
