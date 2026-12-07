// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the WR-669 conic, conic-pair and nodal-quartic round regressions.

use solidcore::{Brep, Kernel, Vec3, blend::{definition_check::BlendFaceKind,
    fillet_executive::{api::fillet_edges, session::FilletSession}, fillet_solver::p1::FilletSurfaceGenerator}, boolean::api_brep::boolean_union,
    geom::{axis2_placement::Axis2Placement, extent2d::Extent2d, vector2d::Point2}, math::Point3,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::SurfParamType},
    primitive::api_primitives::{create_box, create_cone, create_cylinder},
    surface::{implicit::curve_on_quadrics, procedural_blend::exact::ExactClass, surface::{Surface as KernelSurface, SurfaceKind}},
    topology::{EdgeId, brep::{p5::{StitchAndOrientOptions, stitch_and_orient, transform}, sheet::sheet_on},
        edge, edgeuse::p1 as edgeuse, face::p2 as face}};
use solidcore_convert::brep::{to_kernel_body, to_record};
use solidcore_ops::{Body, stitch::open_edges};
use solidcore_record::brep::{Surface, blend::{BlendDefinition, SupportRecord}};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    k.fixes.fillet_exact_round_classes = true;
    let (mut rounded, rim) = tilted_peg(&mut k)?;
    emit_source(&mut k, "conic", &mut rounded, &rim)?;
    fillet_edges(&mut k, &mut rounded, &rim, 1., 1, 1, 1.)?;
    let conic = find(&k, &rounded, ExactClass::Conic)?;
    let original = conic.copy(&k)?;
    observe(&mut k, "conic", original)?;
    let mut turned = conic;
    turned.reverse(&k, SurfParamType::U)?;
    turned.swap_uv(&k)?;
    turned.reparameterize(&k, &Extent2d::from_bounds(-1., 2., 3., 7.))?;
    observe(&mut k, "conic-swapped", turned)?;
    observe_inserted("conic", rounded)?;

    let alpha = 45f64.to_radians();
    let pole = create_cylinder(&mut k, Point3::new(0., 0., -12.), 3., 20.)?;
    let mut skirt = create_cone(&mut k, Point3::new(0., 0., 3. / alpha.sin() - 20.), 20. * alpha.tan(), alpha.tan(), 19.)?;
    tilt(&mut k, &mut skirt, 15f64.to_radians())?;
    let mut rounded = boolean_union(&mut k, pole, skirt)?;
    let rim = select(&k, &rounded, |p| (p.x.hypot(p.y) - 3.).abs() < 1e-3 && p.z > -10. && p.z < 4.)?;
    emit_source(&mut k, "conic-pair", &mut rounded, &rim)?;
    fillet_edges(&mut k, &mut rounded, &rim, 1., 1, 1, 1.)?;
    let pair = find(&k, &rounded, ExactClass::ConicPair)?;
    observe(&mut k, "conic-pair", pair)?;
    observe_inserted("conic-pair", rounded)?;

    let pipe = create_cylinder(&mut k, Point3::new(0., 0., -10.), 3., 20.)?;
    let mut small = create_cylinder(&mut k, Point3::ZERO, 1., 9.5)?;
    let placement = Axis2Placement::new(Point3::new(0.5, 2., 0.), Vec3::Y, Vec3::Z);
    transform(&mut k, &mut small, &placement, None, false)?;
    let mut rounded = boolean_union(&mut k, pipe, small)?;
    let rim = select(&k, &rounded, |p| p.x > 0.5 + 1e-6 && (p.x.hypot(p.y) - 3.).abs() < 1e-6 &&
        ((p.y - 2.).hypot(p.z) - 1.).abs() < 1e-6)?;
    emit_source(&mut k, "nodal-quartic", &mut rounded, &rim)?;
    fillet_edges(&mut k, &mut rounded, &rim, 0.5, 1, 1, 1.)?;
    let quartic = find(&k, &rounded, ExactClass::NodalQuartic)?;
    observe(&mut k, "nodal-quartic", quartic)?;
    observe_nodal_cap_ribs(&k, &rounded)?;
    observe_inserted("nodal-quartic", rounded)?;
    let offsets = [([[1., 0., 0.], [0., 1., 0.], [0., 0., 0.]], [0.; 3], -1.), ([[0.; 3]; 3], [0., 0.5, 0.], 0.)];
    let on = BSplineCurve::create_line_segment(3, Point3::new(1., 0., 0.), Point3::new(1., 0., 1.))?;
    let off = BSplineCurve::create_line_segment(3, Point3::new(2., 0., 0.), Point3::new(2., 0., 1.))?;
    println!("offset-axis-anchor\t{}\t{}", u8::from(curve_on_quadrics(&on, &offsets)?), u8::from(curve_on_quadrics(&off, &offsets)?));
    Ok(())
}

pub fn run_chamfer() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    k.fixes.fillet_exact_round_classes = true;
    let (mut raw, edges) = tilted_peg(&mut k)?;
    emit_source(&mut k, "chamfer", &mut raw, &edges)?;
    for (case, plane_offset, cylinder_offset) in [("equal", 1., 1.), ("unequal", 0.95, 1.05), ("crossing", 0.6, 1.25)] {
        let (mut body, edges) = tilted_peg(&mut k)?;
        k.blend_face_log = Some(Default::default());
        {
            let mut session = FilletSession::new(&mut k, &mut body)?;
            let mut first = Vec::new();
            let mut second = Vec::new();
            for edge in &edges {
                let primary = session.blendable_edgeuse(&k, *edge)?;
                let id = edgeuse::face(session.target(), primary)?.ok_or("no primary chamfer face")?;
                let surface = face::surface(session.target(), id)?.ok_or("no primary chamfer support")?;
                let (a, b) = if matches!(surface.kind(), SurfaceKind::Plane(_)) {
                    (plane_offset, cylinder_offset)
                } else {
                    (cylinder_offset, plane_offset)
                };
                first.push(a);
                second.push(b);
            }
            session.prepare_per_edge_two_offsets(&k, &edges, &first, &second, &[FilletSurfaceGenerator::Linear])?;
            session.do_fillet(&mut k)?;
        }
        let log = k.blend_face_log.take().ok_or("missing chamfer face log")?;
        let mut row = vec![plane_offset, cylinder_offset];
        let mut count = 0;
        for made in log.last() {
            if made.kind != BlendFaceKind::Chamfer { continue; }
            let surface = face::surface(&body, made.face)?.ok_or("missing chamfer form")?;
            let SurfaceKind::BSpline(form) = surface.kind() else { return Err("expected a rational chamfer".into()); };
            if form.degree(SurfParamType::V) != 1 { return Err("expected linear chamfer sections".into()); }
            let chart = face::uv_domain(&body, made.face)?;
            for u in [0.3, 0.5, 0.7] {
                for v in [0., 0.4, 1.] {
                    let point = surface.evaluate_point(&k, chart.evaluate(u, v))?;
                    row.extend([point.x, point.y, point.z]);
                }
            }
            count += 1;
        }
        if count != edges.len() { return Err(format!("{case}: expected {} chamfer forms, got {count}", edges.len()).into()); }
        super::conical_apex_and_torus_offset::emit(case, row);
        stitch_and_orient(&mut k, &mut body, &StitchAndOrientOptions::default())?;
        observe_inserted(case, body)?;
    }
    Ok(())
}

pub fn run_sized_chamfer() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe_sized_chamfers().map_err(|error| error.to_string()))?
        .join().map_err(|_| "sized chamfer probe panicked")??;
    Ok(())
}

fn observe_sized_chamfers() -> Result<(), Box<dyn Error>> {
    use solidcore::blend::chamfer_side::{faces_along, widest_wedge_bound, wedge_at_middle};
    use solidcore::surface::procedural_blend::chamfer::ChamferSize;

    let mut k = Kernel::default();
    for (name, make) in [("box", chamfer_box as fn(&mut Kernel) -> _), ("cylinder", chamfer_cylinder), ("tilted", tilted_peg)] {
        let (mut body, edges) = make(&mut k)?;
        emit_source(&mut k, name, &mut body, &edges)?;
        let mut supports = Vec::new();
        for &edge in &edges {
            let normal_angle = wedge_at_middle(&k, &mut body, edge)?;
            let [(first, x), (second, other_x)] = faces_along(&k, &mut body, edge, Vec3::X)?;
            let [(_, y), (_, other_y)] = faces_along(&k, &mut body, edge, Vec3::Y)?;
            let [(_, z), (_, other_z)] = faces_along(&k, &mut body, edge, Vec3::Z)?;
            let widest = widest_wedge_bound(&k, &mut body, edge, 2e-5)?;
            let (_, order) = to_record(&mut k, &mut body)?;
            for (face, normal) in [(first, [x, y, z]), (second, [other_x, other_y, other_z])] {
                supports.push(order.faces.iter().position(|id| *id == face).ok_or("unmapped chamfer support")? as f64);
                supports.extend(normal);
            }
            supports.extend([normal_angle, widest.wedge, widest.pieces as f64]);
        }
        super::conical_apex_and_torus_offset::emit(&format!("{name}-supports"), supports);
    }

    for (name, make, size, along_plane, insert) in [
        ("box-setbacks", chamfer_box as fn(&mut Kernel) -> _, ChamferSize::Distances([1., 2.]), true, true),
        ("box-chord", chamfer_box, ChamferSize::Chord(2.), true, true),
        ("box-angle-too-large", chamfer_box, ChamferSize::DistanceAngle { distance: 1.2, angle: 2.2 }, true, false),
        ("cylinder-plane-angle", chamfer_cylinder, ChamferSize::DistanceAngle { distance: 1.2, angle: 1. }, true, true),
        ("cylinder-wall-angle", chamfer_cylinder, ChamferSize::DistanceAngle { distance: 1.2, angle: 1. }, false, true),
        ("tilted-unfold", tilted_peg, ChamferSize::Distances([1., 2.]), true, false),
    ] {
        let (mut body, edges) = make(&mut k)?;
        let (_, order) = to_record(&mut k, &mut body)?;
        k.blend_face_log = Some(Default::default());
        let mut row = Vec::new();
        {
            let mut session = FilletSession::new(&mut k, &mut body)?;
            for &edge in &edges {
                let primary = session.blendable_edgeuse(&k, edge)?;
                let second = edgeuse::radial(session.target(), primary)?.ok_or("no radial mate")?;
                let mut named = None;
                for (index, use_) in [primary, second].into_iter().enumerate() {
                    let face = edgeuse::face(session.target(), use_)?.ok_or("no incident face")?;
                    let surface = face::surface(session.target(), face)?.ok_or("no incident support")?;
                    let mut matches = matches!(surface.kind(), SurfaceKind::Plane(_)) == along_plane;
                    if name.starts_with("box-") {
                        let bounds = face::uv_domain(session.target(), face)?;
                        matches = (surface.evaluate_point(&k, bounds.evaluate(0.5, 0.5))?.z - 10.).abs() < 1e-9;
                    }
                    if matches { named = Some((face, index)); break; }
                }
                let (face, index) = named.ok_or("no matching support")?;
                let face_index = order.faces.iter().position(|id| *id == face).ok_or("missing named support")?;
                row.push(face_index as f64);
                match session.prepare_chamfers_along(&k, &[edge], &[size], &[face]) {
                    Ok(offsets) => row.extend([1., offsets[0][index], offsets[0][1 - index]]),
                    Err(error) if name == "box-angle-too-large" => {
                        if !format!("{error:?}").contains("ChamferAngleTooLarge") { return Err(error.into()); }
                        row.extend([0., 0., 0.]);
                    }
                    Err(error) => return Err(error.into()),
                }
            }
            if insert { session.do_fillet(&mut k)?; }
        }
        super::conical_apex_and_torus_offset::emit(name, row);
        if insert {
            let log = k.blend_face_log.take().ok_or("missing sized chamfer face log")?;
            let made = log.last().iter().find(|made| made.kind == BlendFaceKind::Chamfer).ok_or("no sized chamfer face")?;
            let surface = face::surface(&body, made.face)?.ok_or("missing sized chamfer definition")?;
            let bounds = face::uv_domain(&body, made.face)?;
            let mut points = Vec::new();
            for u in [0.15, 0.35, 0.65, 0.85] {
                for v in [0., 0.4, 1.] {
                    let point = surface.evaluate_point(&k, bounds.evaluate(u, v))?;
                    points.extend([point.x, point.y, point.z]);
                }
            }
            super::conical_apex_and_torus_offset::emit(&format!("{name}-points"), points);
        }
    }
    for (name, sizes) in [("tilted-chain", [ChamferSize::Distances([1., 2.]); 2]),
                          ("tilted-chain-mixed", [ChamferSize::Distances([1., 2.]), ChamferSize::Distances([1., 1.])])] {
        let (mut body, edges) = tilted_peg(&mut k)?;
        if edges.len() != sizes.len() { return Err("expected two tilted rim arcs".into()); }
        let mut session = FilletSession::new(&mut k, &mut body)?;
        let mut faces = Vec::new();
        let mut swapped = Vec::new();
        for &edge in &edges {
            let primary = session.blendable_edgeuse(&k, edge)?;
            let first = edgeuse::face(session.target(), primary)?.ok_or("no primary support")?;
            if face::surface(session.target(), first)?.is_some_and(|s| matches!(s.kind(), SurfaceKind::Plane(_))) {
                faces.push(first);
                swapped.push(false);
            } else {
                let mate = edgeuse::radial(session.target(), primary)?.ok_or("no radial support")?;
                faces.push(edgeuse::face(session.target(), mate)?.ok_or("no second support")?);
                swapped.push(true);
            }
        }
        let native = session.prepare_chamfers_along(&k, &edges, &sizes, &faces)?;
        let offsets = native.into_iter().zip(swapped).flat_map(|([a, b], swap)| if swap { [b, a] } else { [a, b] });
        super::conical_apex_and_torus_offset::emit(name, offsets);
    }
    Ok(())
}

fn chamfer_box(k: &mut Kernel) -> Result<(Brep, Vec<EdgeId>), Box<dyn Error>> {
    let body = create_box(k, Point3::ZERO, 20., 15., 10.)?;
    let edges = select(k, &body, |p| p.y.abs() < 1e-9 && (p.z - 10.).abs() < 1e-9)?;
    Ok((body, edges))
}

fn chamfer_cylinder(k: &mut Kernel) -> Result<(Brep, Vec<EdgeId>), Box<dyn Error>> {
    let body = create_cylinder(k, Point3::ZERO, 5., 10.)?;
    let edges = select(k, &body, |p| (p.z - 10.).abs() < 1e-9)?;
    Ok((body, edges))
}

fn tilted_peg(k: &mut Kernel) -> Result<(Brep, Vec<EdgeId>), Box<dyn Error>> {
    let plate = create_box(k, Point3::new(-20., -20., -20.), 40., 40., 20.)?;
    let mut peg = create_cylinder(k, Point3::new(0., 0., -10.), 3., 25.)?;
    tilt(k, &mut peg, 30f64.to_radians())?;
    let body = boolean_union(k, plate, peg)?;
    let rim = select(k, &body, |p| p.z.abs() < 1e-6 && p.x.abs() < 10. && p.y.abs() < 10.)?;
    Ok((body, rim))
}

fn tilt(k: &mut Kernel, b: &mut Brep, angle: f64) -> Result<(), Box<dyn Error>> {
    let placement = Axis2Placement::new(Point3::ZERO, Vec3::X, Vec3::new(0., angle.cos(), angle.sin()));
    transform(k, b, &placement, None, false)?;
    Ok(())
}

fn select(k: &Kernel, body: &Brep, keep: impl Fn(Point3) -> bool) -> Result<Vec<EdgeId>, Box<dyn Error>> {
    let mut selected = Vec::new();
    for id in body.edges().ids() {
        let ivl = edge::interval(body, id)?;
        let curve = edge::curve(body, id)?.ok_or("missing spatial edge")?;
        if keep(curve.evaluate(k, 0.5 * (ivl.min() + ivl.max()), 0, true, false)?[0]) {
            selected.push(id);
        }
    }
    Ok(selected)
}

pub(super) fn emit_source(k: &mut Kernel, name: &str, body: &mut Brep, rim: &[EdgeId]) -> Result<(), Box<dyn Error>> {
    let (record, order) = to_record(k, body)?;
    print!("{name}-ridge");
    for edge in rim {
        let index = order.edges.iter().position(|id| id == edge).ok_or("missing rim in native edge table")?;
        print!("\t{index}");
    }
    println!();
    println!("{name}-source\t{}", serde_json::to_string(&record)?);
    Ok(())
}

fn find(k: &Kernel, body: &Brep, class: ExactClass) -> Result<KernelSurface, Box<dyn Error>> {
    for id in body.faces().ids() {
        let Some(surface) = face::surface(body, id)? else { continue };
        if surface.procedural_blend().and_then(|b| b.exact()).is_some_and(|round| round.class() == class) {
            return Ok(surface.copy(k)?);
        }
    }
    Err(format!("no exact {class:?} round").into())
}

pub(super) fn observe_inserted(name: &str, brep: Brep) -> Result<(), Box<dyn Error>> {
    let faces = brep.faces().ids().count();
    let edges = brep.edges().ids().count();
    let vertices = brep.vertices().ids().count();
    let body = Body::from_kernel(brep);
    let open = open_edges(&body)?.len();
    let manifold = u8::from(body.is_manifold_solid()?);
    let volume = body.volume(1e-6)?;
    let area = body.area(1e-6)?;
    println!("{name}-inserted\t{faces}\t{edges}\t{vertices}\t{open}\t{manifold}\t{volume:.17e}\t{area:.17e}");
    Ok(())
}

fn observe_nodal_cap_ribs(k: &Kernel, body: &Brep) -> Result<(), Box<dyn Error>> {
    let mut ribs = Vec::new();
    for id in body.edges().ids() {
        let mut borders_round = false;
        for incident in edge::faces(body, id, None)? {
            if face::surface(body, incident)?.and_then(|s| s.procedural_blend()).and_then(|b| b.exact())
                .is_some_and(|round| round.class() == ExactClass::NodalQuartic) {
                borders_round = true;
                break;
            }
        }
        if !borders_round {
            continue;
        }
        let curve = edge::curve(body, id)?.ok_or("round boundary has no spatial curve")?;
        let range = edge::interval(body, id)?;
        let points = [0., 0.25, 0.5, 0.75, 1.].into_iter()
            .map(|t| curve.evaluate_point(k, range.evaluate(t))).collect::<Result<Vec<_>, _>>()?;
        if points.iter().all(|p| (p.x - 0.5).abs() < 1e-4) {
            ribs.push(points);
        }
    }
    if ribs.len() != 2 {
        return Err(format!("expected two transverse nodal ribs, got {}", ribs.len()).into());
    }
    ribs.sort_by(|a, b| a[2].z.total_cmp(&b[2].z));
    print!("nodal-quartic-cap-ribs");
    for p in ribs.into_iter().flatten() {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
    }
    println!();
    Ok(())
}

fn observe(k: &mut Kernel, name: &str, surface: KernelSurface) -> Result<(), Box<dyn Error>> {
    let (mut sheet, _) = sheet_on(k, surface, 1e-6)?;
    let (record, _) = to_record(k, &mut sheet)?;
    let rebuilt = to_kernel_body(k, &record, false)?;
    let face = face::surface(&rebuilt, rebuilt.face_list()[0])?.ok_or("missing canal surface")?;
    let domain = record.faces[0].domain;
    print!("{name}");
    for (u, v) in [(0.2, 0.3), (0.49, 0.62), (0.81, 0.74)] {
        let u = domain[0][0] + u * (domain[0][1] - domain[0][0]);
        let v = domain[1][0] + v * (domain[1][1] - domain[1][0]);
        let p = face.evaluate_point(k, Point2::new(u, v))?;
        print!("\t{u:.17e}\t{v:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
    }
    println!();
    println!("{name}-body\t{}", serde_json::to_string(&record)?);

    let mut bent = record.clone();
    let Some(Surface::RationalSpline { homogeneous, .. }) = &mut bent.faces[0].nurbs else {
        return Err("missing rational canal form".into());
    };
    homogeneous[1][1][0] += 0.0125;
    println!("{name}-form-refused\t{}", u8::from(to_kernel_body(k, &bent, false).is_err()));

    let mut bad = record;
    let Surface::Blend { definition } = &mut bad.faces[0].surface else { return Err("missing exact definition".into()) };
    let BlendDefinition::ExactRound(round) = &mut **definition else { return Err("missing exact definition".into()) };
    let SupportRecord::Nurbs { form, .. } = &mut round.supports[0] else { return Err("missing support form".into()) };
    for (i, p) in form.points.iter_mut().enumerate() {
        let w = form.weights.as_ref().map_or(1., |weights| weights[i]);
        for coordinate in p {
            *coordinate += 1e-3 * w;
        }
    }
    println!("{name}-refused\t{}", u8::from(to_kernel_body(k, &bad, false).is_err()));
    println!("{name}-bad\t{}", serde_json::to_string(&bad)?);
    Ok(())
}
