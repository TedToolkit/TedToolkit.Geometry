// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Replays local_extension_reach on translated, tilted, and circular supports.

use solidcore::{Brep, Kernel, Vec3};
use solidcore::blend::fillet_executive::api::fillet_edges;
use solidcore::blend::fillet_section::station::as_b_spline;
use solidcore::boolean::api_brep::boolean_union;
use solidcore::offset::offset_executive::reach::{EdgeBounds, local_extension_reach};
use solidcore::primitive::api_primitives::{create_box, create_cylinder, create_cylinder_surface, create_pyramid};
use solidcore::surface::{plane::Plane, surface::{Surface, SurfaceKind}};
use solidcore::topology::{EdgeId, FaceId, edge, face::p2 as face};
use std::error::Error;

pub fn observe(k: &mut Kernel) -> Result<(), Box<dyn Error>> {
    let mut cube = create_box(k, Vec3::ZERO, 1., 2., 3.)?;
    let top = face_toward(&cube, Vec3::Z).ok_or("top")?;
    let wall = face_toward(&cube, Vec3::X).ok_or("wall")?;
    let raised = Surface::from(Plane::from_normal(Vec3::new(0., 0., 3.5), Vec3::Z));
    let tilted = Surface::from(Plane::from_normal(Vec3::new(0.5, 1., 3.), Vec3::new(0., -0.3_f64.sin(), 0.3_f64.cos())));
    let apart = Surface::from(Plane::from_normal(Vec3::new(0., 0., 4.), Vec3::Z));
    local(k, &mut cube, "local-raised", &[(top, &raised)], None)?;
    local(k, &mut cube, "local-tilted", &[(top, &tilted)], None)?;
    local(k, &mut cube, "local-apart", &[(wall, &apart)], None)?;
    local(k, &mut cube, "local-unchanged", &[], None)?;
    let mut pyramid = create_pyramid(k, Vec3::ZERO, 2., 1.)?;
    let s = 0.5_f64.sqrt();
    let normal = Vec3::new(0., -s, s);
    let side = face_toward(&pyramid, normal).ok_or("pyramid side")?;
    let inward = Surface::from(Plane::from_normal(Vec3::Z - normal * 0.1, normal));
    local(k, &mut pyramid, "local-pyramid", &[(side, &inward)], Some("local-pyramid-record"))?;

    let mut tube = create_cylinder(k, Vec3::ZERO, 2., 4.)?;
    let side = curved_faces(&tube).into_iter().next().ok_or("tube wall")?;
    let wider = Surface::from(create_cylinder_surface(k, -Vec3::Z, 2.4, 6.)?);
    local(k, &mut tube, "local-cylinder", &[(side, &wider)], None)?;
    let mut rounded = create_box(k, Vec3::ZERO, 20., 20., 20.)?;
    let guide = rounded.edges().ids().find(|&id| {
        edge::start_end_vertices(&rounded, id).is_ok_and(|(a, b)| [a, b].into_iter().flatten().all(|v| {
            rounded.vertex(v).is_ok_and(|vertex| vertex.point.x == 20. && vertex.point.y == 20.)
        }))
    }).ok_or("round guide")?;
    k.fixes.fillet_exact_round_classes = true;
    fillet_edges(k, &mut rounded, &[guide], 5., 1, 1, 1.)?;
    let side = face_toward(&rounded, Vec3::X).ok_or("rounded side")?;
    let round = curved_faces(&rounded).into_iter().next().ok_or("round face")?;
    let moved_side = Surface::from(Plane::from_normal(Vec3::new(19.9, 0., 0.), Vec3::X));
    local(k, &mut rounded, "local-round-plane", &[(side, &moved_side)], Some("local-round-record"))?;
    let separated_side = Surface::from(Plane::from_normal(Vec3::new(20.1, 0., 0.), Vec3::X));
    local(k, &mut rounded, "local-round-separated", &[(side, &separated_side)], None)?;
    let wider = Surface::from(create_cylinder_surface(k, Vec3::new(15., 15., -1.), 5.1, 22.)?);
    local(k, &mut rounded, "local-round-cylinder", &[(round, &wider)], None)?;
    let bare = Surface::from(as_b_spline(k, rounded.face(round)?.surface.as_ref().ok_or("round surface")?)?
        .ok_or("round spline")?.into_owned());
    let retained = [(round, &bare)];
    local_with_retained(k, &mut rounded, "local-net-plane", &[(side, &moved_side)], &retained, None)?;
    let floor = face_toward(&rounded, -Vec3::Z).ok_or("rounded floor")?;
    let tilted_floor = Surface::from(Plane::from_normal(Vec3::new(15., 15., -0.2), Vec3::new(0.05, 0., 1.)));
    local_with_retained(k, &mut rounded, "local-net-tilted-floor", &[(floor, &tilted_floor)], &retained, None)?;

    let left = create_cylinder(k, Vec3::new(-1., 0., 0.), 1.9, 4.)?;
    let right = create_cylinder(k, Vec3::new(1., 0., 0.), 1.9, 4.)?;
    let mut joined = boolean_union(k, left, right)?;
    let walls = curved_faces(&joined);
    let mut supports = Vec::new();
    for &id in &walls {
        let face = joined.face(id)?;
        let surface = face.surface.as_ref().ok_or("wall geometry")?;
        let at = surface.evaluate_point(k, face.uv_domain.evaluate(0.5, 0.5))?;
        let x = if at.x < 0. { -1. } else { 1. };
        supports.push(Surface::from(create_cylinder_surface(k, Vec3::new(x, 0., -1.), 2., 6.)?));
    }
    let moved: Vec<_> = walls.into_iter().zip(&supports).collect();
    local(k, &mut joined, "local-parallel-cylinders", &moved, Some("local-parallel-cylinders-record"))?;
    Ok(())
}

fn face_toward(body: &Brep, direction: Vec3) -> Option<FaceId> {
    body.faces().ids().find(|&id| {
        let surface = body.face(id).ok().and_then(|f| f.surface.as_ref());
        let Some(SurfaceKind::Plane(plane)) = surface.map(Surface::kind) else { return false; };
        let normal = plane.position().z_axis();
        let Some(side) = face::outer_faceuse(body, id).ok().flatten() else { return false; };
        let reversed = body.faceuse(side).is_ok_and(|f| f.orientation == solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType::Opposite);
        ((if reversed { -normal } else { normal }) - direction).length() < 1e-10
    })
}

fn curved_faces(body: &Brep) -> Vec<FaceId> {
    body.faces().ids().filter(|&id| {
        body.face(id).ok().and_then(|f| f.surface.as_ref()).is_some_and(|s| !matches!(s.kind(), SurfaceKind::Plane(_)))
    }).collect()
}

fn local(k: &mut Kernel, body: &mut Brep, key: &str, moved: &[(FaceId, &Surface)], record_key: Option<&str>) -> Result<(), Box<dyn Error>> {
    local_with_retained(k, body, key, moved, &[], record_key)
}

fn local_with_retained(k: &mut Kernel, body: &mut Brep, key: &str, moved: &[(FaceId, &Surface)], retained: &[(FaceId, &Surface)],
    record_key: Option<&str>) -> Result<(), Box<dyn Error>> {
    let (record, order) = solidcore_convert::brep::to_record(k, body)?;
    if let Some(key) = record_key {
        println!("{key}\t{}", serde_json::to_string(&record)?);
    }
    let bits = |edges: &[EdgeId]| -> u64 {
        edges.iter().map(|id| 1_u64 << order.edges.iter().position(|edge| edge == id).unwrap()).sum()
    };
    let mut bounds = EdgeBounds::default();
    let mut row = Vec::new();
    for &(id, _) in moved {
        row.push(order.faces.iter().position(|face| *face == id).ok_or("replacement face order")? as f64);
    }
    print!("{key}\t{}", moved.len());
    for id in row { print!("\t{id}"); }
    for &id in &order.faces {
        let side = face::outer_faceuse(body, id)?.ok_or("outward face use")?;
        let reverse = body.faceuse(side)?.orientation == solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType::Opposite;
        let value = local_extension_reach(k, body, side, moved, retained, 1e-3, &mut bounds)
            .map_err(|e| format!("{key} face {id:?}: {e}"))?.ok_or("missing reach")?;
        print!("\t{}\t{:.17e}\t{:.17e}\t{}\t{}", u8::from(reverse), value.reach, value.shift, bits(&value.apart), bits(&value.crossing));
    }
    println!();
    Ok(())
}
