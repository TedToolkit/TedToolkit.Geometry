// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the surface-level offset checks in wr669_exact_round_classes.rs and wr698_gn_round_is_its_definition.rs.

use solidcore::{Brep, EntityRef, Kernel, Vec3};
use solidcore::blend::fillet_executive::api::fillet_edges;
use solidcore::boolean::api_brep::boolean_union;
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::attribute::{Attribute, Behavior};
use solidcore::mass::integrator::properties::{brep_area, brep_volume_default};
use solidcore::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use solidcore::offset::offset_executive::p2::{OffsetOptions, offset_brep_simple};
use solidcore::primitive::api_primitives::{create_box, create_cylinder, create_sphere};
use solidcore::query::api_queries::edge_closest_point;
use solidcore::surface::surface::{Surface, SurfaceKind};
use solidcore::topology::{EdgeId, brep::p5::transform};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    let mut exact = Kernel::default();
    exact.fixes.fillet_exact_round_classes = true;
    let mut cube = create_box(&mut exact, Vec3::ZERO, 40., 30., 20.)?;
    let edge = nearest(&exact, &cube, Vec3::new(20., 30., 20.));
    fillet_edges(&mut exact, &mut cube, &[edge], 2., 1, 1, 1.)?;
    let line = read_round(&cube, true)?;
    observe(&exact, line, "line-out", 0.5)?;
    observe(&exact, line, "line-in", -0.5)?;
    observe(&exact, line, "line-collapse", -2.)?;
    let plate = create_box(&mut exact, Vec3::new(-10., -10., 0.), 20., 20., 4.)?;
    let boss = create_cylinder(&mut exact, Vec3::new(0., 0., 2.), 3., 8.)?;
    let mut body = boolean_union(&mut exact, plate, boss)?;
    let (sharp_record, _) = solidcore_convert::brep::to_record(&mut exact, &mut body)?;
    println!("solid-sharp-boss-record\t{}", serde_json::to_string(&sharp_record)?);
    let mut sharp = solidcore::topology::brep::p3::brep_copy(&mut exact, &body)?;
    let offset = offset_brep_simple(&mut exact, &mut sharp, options(-0.25))?;
    describe_offset(&exact, offset, "solid-sharp-boss-in")?;
    let edge = nearest(&exact, &body, Vec3::new(3., 0., 4.));
    fillet_edges(&mut exact, &mut body, &[edge], 1., 1, 1, 1.)?;
    let circle = read_round(&body, true)?;
    observe(&exact, circle, "circle-positive", 0.25)?;
    observe(&exact, circle, "circle-negative", -0.25)?;
    ring_solid_offsets(&mut exact, &mut body)?;

    let mut k = Kernel::new(&solidcore::kernel::KernelOptions::default());
    let plate = create_box(&mut k, Vec3::ZERO, 60., 40., 10.)?;
    let mut pipe = create_cylinder(&mut k, Vec3::ZERO, 10., 60.)?;
    let phi = 4.0_f64.to_radians();
    let place = Axis2Placement::new(Vec3::new(0., 20., 16.), Vec3::new(-phi.sin(), 0., -phi.cos()), Vec3::Y);
    transform(&mut k, &mut pipe, &place, None, false)?;
    let mut body = boolean_union(&mut k, plate, pipe)?;
    let edge = nearest(&k, &body, Vec3::new(30., 29.2, 10.));
    fillet_edges(&mut k, &mut body, &[edge], 2., 1, 1, 1.)?;
    let procedural = read_round(&body, false)?;
    observe(&k, procedural, "concave-positive", 0.5)?;
    observe(&k, procedural, "concave-negative", -0.5)?;
    observe(&k, procedural, "concave-collapse", 2.)?;
    let (record, order) = solidcore_convert::brep::to_record(&mut k, &mut body)?;
    let index = order.faces.iter().position(|&id| matches!(body.face(id).unwrap().surface.as_ref().unwrap().kind(),
        SurfaceKind::ProceduralBlend(_))).unwrap();
    println!("concave-index\t{index}");
    println!("concave-record\t{}", serde_json::to_string(&record)?);
    solid_offsets()?;
    Ok(())
}

fn ring_solid_offsets(k: &mut Kernel, body: &mut Brep) -> Result<(), Box<dyn Error>> {
    let (mut record, order) = solidcore_convert::brep::to_record(k, body)?;
    let index = order.faces.iter().position(|&id| body.face(id).unwrap().surface.as_ref().unwrap()
        .procedural_blend().is_some_and(|p| p.exact().is_some())).ok_or("Missing exact circle definition")?;
    let surface = body.face(order.faces[index])?.surface.as_ref().ok_or("Missing circle round")?;
    include_analytic_definition(k, surface, &mut record.faces[index])?;
    println!("solid-ring-index\t{index}");
    println!("solid-ring-record\t{}", serde_json::to_string(&record)?);
    for (name, distance) in [("out", 0.25), ("in", -0.25), ("collapse", 1.), ("past", 1.25)] {
        let mut copy = solidcore::topology::brep::p3::brep_copy(k, body)?;
        let key = format!("solid-ring-{name}");
        match offset_brep_simple(k, &mut copy, options(distance)) {
            Ok(result) => describe_offset(k, result, &key)?,
            Err(e) if distance >= 1. && e.to_string().contains("upstream status 1001") => println!("{key}\t-1"),
            Err(e) => return Err(format!("ring offset {name}: {e}").into()),
        }
    }
    Ok(())
}

fn solid_offsets() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    k.fixes = solidcore::kernel::UpstreamFixes::all();
    for (label, order) in [("line", 1), ("chord", 0)] {
        let mut body = create_box(&mut k, Vec3::ZERO, 40., 30., 20.)?;
        let edge = nearest(&k, &body, Vec3::new(20., 30., 20.));
        fillet_edges(&mut k, &mut body, &[edge], 2., order, 1, 1.)?;
        let (mut record, order) = solidcore_convert::brep::to_record(&mut k, &mut body)?;
        let index = order.faces.iter().position(|&id| body.face(id).unwrap().surface.as_ref().unwrap()
            .procedural_blend().is_some_and(|p| p.exact().is_some())).ok_or("Missing exact definition")?;
        let surface = body.face(order.faces[index])?.surface.as_ref().ok_or("Missing round")?;
        include_analytic_definition(&k, surface, &mut record.faces[index])?;
        println!("solid-{label}-index\t{index}");
        println!("solid-{label}-record\t{}", serde_json::to_string(&record)?);
        if label == "chord" {
            let uv = surface.natural_uv_domain_with_nurb(&k)?.evaluate(0.45, 0.6);
            let moved = surface.create_offset_surface(&k, 0.5, 1e-5)?.ok_or("Missing chamfer offset")?;
            let p = moved.evaluate_point(&k, uv)?;
            println!("chord-surface\t{}\t{:.17e}\t{:.17e}\t{:.17e}", u32::from(moved.procedural_blend().is_some()), p.x, p.y, p.z);
        }
        for (sense, distance) in [("out", 0.5), ("in", -0.5), ("deep", -2.5)] {
            let mut source = solidcore::topology::brep::p3::brep_copy(&mut k, &body)?;
            let offset = offset_brep_simple(&mut k, &mut source, options(distance))?;
            describe_offset(&k, offset, &format!("solid-{label}-{sense}"))?;
        }
    }
    let mut cylinder = create_cylinder(&mut k, Vec3::new(3., 4., 5.), 5., 8.)?;
    let mut sphere = create_sphere(&mut k, Vec3::new(3., 4., 5.), 5.)?;
    let offset = offset_brep_simple(&mut k, &mut cylinder, options(-0.5))?;
    describe_offset(&k, offset, "solid-cylinder-in")?;
    let offset = offset_brep_simple(&mut k, &mut sphere, options(0.5))?;
    describe_offset(&k, offset, "solid-sphere-out")?;

    let mut box_body = create_box(&mut k, Vec3::ZERO, 10., 10., 10.)?;
    for face in box_body.face_list().to_vec() {
        let center = face_center(&box_body, face)?;
        let coords = [center.x, center.y, center.z];
        let index = coords.iter().position(|c| (*c - 5.).abs() > 4.).ok_or("Missing side")?;
        let tag = 10007 + 2 * index as u64 + u64::from(coords[index] > 5.);
        box_body.add_attribute(EntityRef::Face(face), Attribute::long(tag, tag as i64, Behavior::Copy))?;
    }
    let tagged_offset = offset_brep_simple(&mut k, &mut box_body, options(1.))?;
    for face in tagged_offset.face_list().to_vec() {
        let tags = tagged_offset.entity_attributes(EntityRef::Face(face)).into_iter().map(|(_, a)| a.attribute_id())
            .filter(|&id| (10007..10013).contains(&id)).collect::<Vec<_>>();
        let [tag] = tags.as_slice() else { return Err("The offset face has no unique source tag".into()); };
        let center = face_center(&tagged_offset, face)?;
        println!("owner-{}\t{}\t{}\t{}", tag - 10007, center.x, center.y, center.z);
    }
    Ok(())
}

fn include_analytic_definition(k: &Kernel, source: &Surface, face: &mut solidcore_record::brep::Face) -> Result<(), Box<dyn Error>> {
    use solidcore::surface::procedural_blend::{convert::exact_to_record, record::{ExactRoundDefinition, FaceDefinition}};
    use solidcore_record::brep::Surface as RecordSurface;
    let exact = exact_to_record(k, source)?;
    // The ordinary B-rep exporter publishes analytic faces directly. Include the
    // in-memory definition explicitly so the round and chord paths can be replayed.
    if face.nurbs.is_none() {
        let RecordSurface::Plane { origin, u_axis, v_axis } = face.surface else { return Err("Expected a plane chart".into()); };
        let [u, v] = face.domain;
        face.nurbs = Some(RecordSurface::Spline { u_knots: vec![u[0], u[0], u[1], u[1]], v_knots: vec![v[0], v[0], v[1], v[1]],
            points: u.into_iter().map(|s| v.into_iter().map(|t| std::array::from_fn(|i| origin[i] + s * u_axis[i] + t * v_axis[i])).collect()).collect() });
    }
    let definition = FaceDefinition::ExactRound(Box::new(ExactRoundDefinition {
        class: exact.class, supports: exact.supports, radius: exact.radius, order: exact.order, leader: exact.leader,
        inputs: exact.inputs, chamfer: exact.chamfer, leader_map: exact.leader_map, net_kind: exact.net.kind,
    }));
    face.surface = RecordSurface::Blend { definition: Box::new(solidcore_convert::blend::record_blend(definition)) };
    Ok(())
}

fn options(distance: f64) -> OffsetOptions {
    OffsetOptions { distance, extend_convex_edges: true, merge_results: true }
}

fn face_center(body: &Brep, face: solidcore::topology::FaceId) -> solidcore::Result<Vec3> {
    let vertices = solidcore::query::face::p2::face_vertices(body, face, false, None)?;
    let mut total = Vec3::ZERO;
    for &vertex in &vertices {
        total += body.vertex(vertex)?.point;
    }
    Ok(total / vertices.len() as f64)
}

fn describe_offset(k: &Kernel, mut body: Brep, label: &str) -> Result<(), Box<dyn Error>> {
    let mut radius = 0.;
    let mut count = 0;
    for &face in body.face_list() {
        if let Some(exact) = body.face(face)?.surface.as_ref().and_then(|s| s.procedural_blend()).and_then(|b| b.exact()) {
            radius = exact.radius();
            count += 1;
        }
    }
    let volume = brep_volume_default(k, &mut body, 1e-8)?;
    let area = brep_area(k, &mut body, 1e-8)?;
    println!("{label}\t{}\t{}\t{}\t{volume:.17e}\t{area:.17e}\t{count}\t{radius:.17e}",
        body.face_list().len(), body.edge_list().len(), body.vertices().len());
    Ok(())
}

fn nearest(k: &Kernel, body: &Brep, at: Vec3) -> EdgeId {
    body.edge_list().iter().copied().filter_map(|id| edge_closest_point(k, body, id, at).ok().map(|value| (id, value.closest.distance)))
        .min_by(|a, b| a.1.total_cmp(&b.1)).unwrap().0
}

fn read_round(body: &Brep, exact: bool) -> Result<&Surface, Box<dyn Error>> {
    body.face_list().iter().filter_map(|&id| body.face(id).ok()?.surface.as_ref()).find(|s| {
        if exact { s.procedural_blend().is_some_and(|p| p.exact().is_some()) }
        else { matches!(s.kind(), SurfaceKind::ProceduralBlend(p) if p.order() == 1) }
    }).ok_or_else(|| "No matching round".into())
}

fn observe(k: &Kernel, source: &Surface, label: &str, distance: f64) -> Result<(), Box<dyn Error>> {
    let tolerance = 1e-5;
    let collapsed = source.offset_collapses(k, distance, tolerance)?;
    let offset = source.create_offset_surface(k, distance, tolerance)?;
    let Some(offset) = offset else {
        println!("{label}\t{}", u32::from(collapsed));
        return Ok(());
    };
    let result = offset.procedural_blend().ok_or_else(|| format!("{label}: offset has no round definition ({})", offset.type_code()))?;
    let radius = result.exact().map(|exact| exact.radius()).or_else(|| match offset.kind() {
        SurfaceKind::ProceduralBlend(value) => value.offset(0),
        _ => None,
    }).ok_or("No offset radius")?;
    let bounds = source.natural_uv_domain_with_nurb(k)?;
    let uv = bounds.evaluate(0.45, 0.6);
    let e = source.evaluate(k, uv, 1, 1, EvaluateFlags::default())?;
    let n = e[1][0].cross(e[0][1]).unitize()?;
    let p = offset.evaluate_point(k, uv)?;
    let recertified = result.recertify(k)?;
    println!("{label}\t{}\t{radius:.17e}\t{:.17e}\t{}\t{}\t{:.17e}\t{:.17e}\t{:.17e}",
        u32::from(collapsed), (p - e[0][0]).dot(n), u32::from(result.exact().is_some()), u32::from(recertified <= result.bound()),
        p.x, p.y, p.z);
    Ok(())
}
