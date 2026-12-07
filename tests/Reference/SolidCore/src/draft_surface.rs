// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the plane, cone and cylinder cases in solidcore/src/offset/draft.rs.

use solidcore::{Brep, Kernel, Vec3, boolean::api_brep::boolean_difference};
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::offset::draft::{Draft, DraftRefusal, draft_surface};
use solidcore::primitive::api_primitives::{create_box, create_cone, create_cylinder, create_sphere};
use solidcore::surface::surface::SurfaceKind;
use solidcore::surface::procedural_blend::convert::{draft_rebuild, draft_to_record};
use solidcore::topology::{FaceId, face::p2::outer_faceuse};
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use std::error::Error;

const ANGLE: f64 = 5.0 * std::f64::consts::PI / 180.0;

fn main() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let mut block = create_box(&mut k, Vec3::ZERO, 10., 10., 10.)?;
    let side = plane_face(&block, Vec3::X).ok_or("side")?;
    let top = plane_face(&block, Vec3::Z).ok_or("top")?;
    emit(&mut k, &mut block, "box", &[
        ("side", side, Vec3::ZERO, Vec3::Z, Vec3::Z, ANGLE),
        ("oblique", side, Vec3::new(0., 0., 1.2), Vec3::new(0., 0.6, 0.8), Vec3::Z, ANGLE),
        ("top-refused", top, Vec3::ZERO, Vec3::Z, Vec3::Z, ANGLE),
        ("pull-in-plane", side, Vec3::ZERO, Vec3::X, Vec3::Z, ANGLE),
        ("parallel", side, Vec3::ZERO, Vec3::X, Vec3::new(1e-7, 0., 1.), ANGLE),
        ("beyond-hinge", side, Vec3::ZERO, Vec3::new(0., 1., 0.01), Vec3::Z, ANGLE),
    ])?;

    let mut pin = create_cylinder(&mut k, Vec3::ZERO, 5., 10.)?;
    let side = cone_face(&pin, 5.).ok_or("pin")?;
    emit(&mut k, &mut pin, "pin", &[
        ("pin", side, Vec3::ZERO, Vec3::Z, Vec3::Z, ANGLE),
        ("back-pull", side, Vec3::new(0., 0., 2.), Vec3::new(0.6, 0., 0.8), -Vec3::Z, ANGLE),
        ("axis-mismatch", side, Vec3::ZERO, Vec3::Z, Vec3::X, ANGLE),
        ("axis-in-plane", side, Vec3::ZERO, Vec3::X, Vec3::Z, ANGLE),
        ("closes", side, Vec3::ZERO, Vec3::Z, Vec3::Z, 0.6),
    ])?;

    let mut frustum = create_cone(&mut k, Vec3::new(2., 3., -1.), 5., 3., 10.)?;
    let side = frustum.faces().ids().find(|&id| frustum.face(id).is_ok_and(|f|
        f.surface.as_ref().is_some_and(|s| matches!(s.kind(), SurfaceKind::Cone(_))))).ok_or("cone")?;
    emit(&mut k, &mut frustum, "cone", &[("cone", side, Vec3::new(0., 0., 2.), Vec3::Z, Vec3::Z, -ANGLE)])?;

    let stock = create_cylinder(&mut k, Vec3::ZERO, 8., 10.)?;
    let core = create_cylinder(&mut k, -Vec3::Z, 3., 12.)?;
    let mut tube = boolean_difference(&mut k, stock, core)?;
    let bore = cone_face(&tube, 3.).ok_or("bore")?;
    emit(&mut k, &mut tube, "hole", &[("hole", bore, Vec3::ZERO, Vec3::Z, Vec3::Z, ANGLE)])?;

    let mut sphere = create_sphere(&mut k, Vec3::ZERO, 5.)?;
    let face = sphere.faces().ids().next().ok_or("sphere")?;
    emit(&mut k, &mut sphere, "sphere", &[("sphere-refused", face, Vec3::ZERO, Vec3::Z, Vec3::Z, ANGLE)])?;
    Ok(())
}

fn plane_face(body: &Brep, direction: Vec3) -> Option<FaceId> {
    body.faces().ids().find(|&id| {
        let Some(SurfaceKind::Plane(plane)) = body.face(id).ok().and_then(|f| f.surface.as_ref()).map(|s| s.kind()) else { return false; };
        let Some(side) = outer_faceuse(body, id).ok().flatten() else { return false; };
        let reverse = body.faceuse(side).is_ok_and(|u| u.orientation == OrientType::Opposite);
        let normal = plane.position().z_axis();
        ((if reverse { -normal } else { normal }) - direction).length() < 1e-10
    })
}

fn cone_face(body: &Brep, radius: f64) -> Option<FaceId> {
    body.faces().ids().find(|&id| {
        let Some(SurfaceKind::Cone(cone)) = body.face(id).ok().and_then(|f| f.surface.as_ref()).map(|s| s.kind()) else { return false; };
        (cone.canonical().radius - radius).abs() < 1e-10
    })
}

type Case<'a> = (&'a str, FaceId, Vec3, Vec3, Vec3, f64);

fn emit(k: &mut Kernel, body: &mut Brep, name: &str, cases: &[Case<'_>]) -> Result<(), Box<dyn Error>> {
    let (record, order) = solidcore_convert::brep::to_record(k, body)?;
    println!("{name}-record\t{}", serde_json::to_string(&record)?);
    for &(key, id, origin, neutral, pull, angle) in cases {
        let draft = Draft::new(origin, neutral, pull, angle)?;
        let index = order.faces.iter().position(|&face| face == id).ok_or("face order")?;
        print!("{key}\t{index}");
        for p in [origin, neutral, pull] { print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z); }
        print!("\t{angle:.17e}");
        match draft_surface(k, body, id, &draft)? {
            Ok(mut drafted) => {
                let blend = drafted.procedural_blend().ok_or("missing draft definition")?;
                if blend.recertify(k)? != 0.0 { return Err("unexpected nonzero bound".into()); }
                let face = body.face(id)?;
                let source = face.surface.as_ref().ok_or("source")?;
                print!("\t0");
                for (u, v) in [(0., 0.), (0., 1.), (0.13, 0.29), (0.37, 0.83), (0.66, 0.51), (1., 1.)] {
                    let uv = face.uv_domain.evaluate(u, v);
                    let p = source.evaluate_point(k, uv)?;
                    let q = drafted.evaluate_point(k, uv)?;
                    print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
                        uv.x, uv.y, p.x, p.y, p.z, q.x, q.y, q.z);
                }
                println!();
                let record = draft_to_record(k, &drafted)?;
                let json = serde_json::to_string(&record)?;
                let decoded = serde_json::from_str(&json)?;
                if draft_to_record(k, &draft_rebuild(k, &decoded)?)? != record {
                    return Err("a rebuilt draft changed its record".into());
                }
                println!("{key}-definition\t{json}");
                if matches!(key, "oblique" | "pin" | "cone") {
                    drafted.transform(k, &Axis2Placement::IDENTITY, Some(Vec3::new(2., 2., 2.)))?;
                    let mut turn = Axis2Placement::IDENTITY;
                    turn.rotate_about_axis_at_point(0.7, Vec3::new(1., 2., 3.), Vec3::new(0., 0.6, 0.8));
                    drafted.transform(k, &turn, None)?;
                    let moved = draft_to_record(k, &drafted)?;
                    draft_rebuild(k, &moved)?;
                    println!("{key}-moved-definition\t{}", serde_json::to_string(&moved)?);
                }
                continue;
            }
            Err(refusal) => print!("\t{}", match refusal {
                DraftRefusal::NotPlaneOrCone => 1, DraftRefusal::PlaneAcrossPull => 2, DraftRefusal::PullInNeutralPlane => 3,
                DraftRefusal::PlaneParallelToNeutral => 4, DraftRefusal::AngleBeyondHinge => 5,
                DraftRefusal::HingeAlongPull => 6, DraftRefusal::AxisNotAlongPull => 7,
                DraftRefusal::AxisInNeutralPlane => 8, DraftRefusal::SenseNotProved => 9, DraftRefusal::ConeCloses => 10,
            }),
        }
        println!();
    }
    Ok(())
}
