// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises chart relocation, crossed poles and missing-seam face repair in heal/heal_data/p3.rs.

#[path = "face_pole_fixture.rs"]
mod pole_fixtures;

use solidcore::{
    Brep, FaceId, Kernel, Point2, Point3, Result, Vec3,
    curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}, line::Line},
    geom::{context::{ALL_MARKS, MarkLock}, extent1d::Extent1d, tol::USE_DEFAULT},
    heal::{face_props::HealerOpType, heal_data::p2::{HealData, PropsStore}},
    nurbs::{b_spline_surface::SurfParamType, b_spline_surface_n_lib::p2::OrientType},
    primitive::api_primitives::{create_box, create_cylinder_surface, create_torus_surface},
    surface::surface::Surface,
    topology::{
        brep::{p1::{self, HealLoopHandle}, p2::ArenaNotifyState, p3::new_brep, p7::{FaceCurvesInput, make_face_with_curves}},
        brep_cache::{CacheObject, arena_identity},
        face::p4::{HasSeamProblemOptions, has_seam_problem_in_brep_mut},
        topology_traverser::Marks,
    },
};

fn main() -> Result<()> {
    for name in ["planar", "crossed-cylinder", "crossed-hole", "crossed-v", "near-miss", "clear", "torus-both"] {
        let mut kernel = Kernel::default();
        let (mut body, face) = build_case(&mut kernel, name)?;
        emit(name, "before", findings(&kernel, &mut body, face)?);
        let initial = position(&kernel, &body, face)?;
        let mut data = HealData::<HealLoopHandle>::with_targets(&p1::vertices(&body, None)?, &p1::edges(&body, None)?, &[face]);
        data.cache_face_props_gaps(&kernel, &mut body, HealerOpType::CacheFacepropsGaps)?;
        // The fixture already has its authored zones. Isolate Stage 2 and MoveSeam from the preceding edits.
        data.done_heal_op = HealerOpType::FixBadgaps;
        data.cache_face_props_stage2(&kernel, &mut body, HealerOpType::CacheFaceprops2)?;
        data.done_heal_op = HealerOpType::CacheFaceprops2;
        let mut lock = MarkLock::new(std::slice::from_mut(&mut kernel.context), 0, ALL_MARKS)?;
        data.fix_move_seam(&mut kernel, &mut body, &mut Marks::default(), &lock, HealerOpType::FixMoveseam)?;
        lock.release(std::slice::from_mut(&mut kernel.context))?;
        emit(name, "after", findings(&kernel, &mut body, face)?);
        let final_position = position(&kernel, &body, face)?;
        emit(name, "position", [initial.x, initial.y, initial.z, final_position.x, final_position.y, final_position.z,
            p1::faces(&body, None)?.len() as f64, p1::edges(&body, None)?.len() as f64, p1::vertices(&body, None)?.len() as f64]);
        observe_seam_edge_split(name)?;
        observe_face_partition(name)?;
    }
    for index in 0..6 {
        observe_pole_split(index)?;
    }
    Ok(())
}

const VOXEL_ANCHORS: [Point3; 2] = [Vec3::new(-20., -20., -20.), Vec3::new(20., 20., 20.)];

fn prepare_stage2(k: &Kernel, body: &mut Brep, face: FaceId) -> Result<(HealData<HealLoopHandle>, Vec<solidcore::VertexId>)> {
    let mut vertices = p1::vertices(body, None)?;
    // Bound the healer's incremental voxel grid around the whole patch. Its original
    // corner vertices alone do not bound the seam points on a circular arc.
    for point in VOXEL_ANCHORS {
        vertices.push(body.add_vertex_record(solidcore::topology::Vertex { point, tolerance: 1e-5, ..Default::default() })?);
    }
    let mut data = HealData::<HealLoopHandle>::with_targets(&vertices, &p1::edges(body, None)?, &[face]);
    data.cache_vertex_props(k, body, HealerOpType::CacheVertexprops)?;
    data.cache_coin_vertices(k, body, HealerOpType::CacheCoinVertices)?;
    data.cache_face_props_gaps(k, body, HealerOpType::CacheFacepropsGaps)?;
    data.done_heal_op = HealerOpType::FixBadgaps;
    data.cache_face_props_stage2(k, body, HealerOpType::CacheFaceprops2)?;
    Ok((data, vertices))
}

fn observe_pole_split(index: usize) -> Result<()> {
    let name = format!("pole-{index}");
    let mut k = Kernel::default();
    let (mut body, order) = solidcore_convert::brep::to_kernel(&mut k, &pole_fixtures::fixture(index), true)
        .expect("the authored pole fixture converts to a native body");
    let (mut data, vertices) = prepare_stage2(&k, &mut body, order.faces[0])?;
    let mut candidates = Vec::new();
    for &id in &data.bad_face_props_crossed_pole.prob_array {
        let props = &data.face_props.props(id)?.props;
        let source_index = order.edges.iter().position(|edge| Some(*edge) == props.crossed_pole_edge).unwrap();
        candidates.extend([source_index as f64, props.crossed_pole_parameter]);
    }
    emit(&name, "crossing", std::iter::once((candidates.len() / 2) as f64).chain(candidates));
    split_boundary_edges(&mut k, &mut body, &mut data)?;
    emit_topology(&name, "edge-split", &body)?;
    emit_new_vertices(&name, "edge-split-points", &body, &vertices)
}

fn observe_seam_edge_split(name: &str) -> Result<()> {
    let mut k = Kernel::default();
    let (mut body, face) = build_case(&mut k, name)?;
    let (mut data, vertices) = prepare_stage2(&k, &mut body, face)?;
    split_boundary_edges(&mut k, &mut body, &mut data)?;
    emit_topology(name, "edge-split", &body)?;
    emit(name, "post-edges", findings(&k, &mut body, face)?);
    let loops = solidcore::topology::face::p2::loops(&body, face, false, None)?;
    let mut anchors = 0;
    for loop_id in loops {
        let use_id = body.loop_(loop_id)?.loopuse.unwrap();
        anchors += usize::from(solidcore::topology::loopuse::is_vertex_loopuse(&body, use_id)?);
    }
    emit(name, "edge-split-anchors", [anchors]);
    emit_new_vertices(name, "edge-split-points", &body, &vertices)?;
    let after_edges = p1::vertices(&body, None)?;
    data.done_heal_op = HealerOpType::FixSplitedgeAtseam;
    data.fix_split_face_at_seams(&mut k, &mut body, HealerOpType::FixSplitfaceAtseams)?;
    emit_topology(name, "staged-face-split", &body)?;
    emit(name, "staged-final-flags", findings(&k, &mut body, face)?);
    let final_vertices = p1::vertices(&body, None)?;
    emit(name, "staged-retained-vertices", [after_edges.iter().filter(|id| final_vertices.contains(id)).count() - VOXEL_ANCHORS.len()]);
    Ok(())
}

fn split_boundary_edges(k: &mut Kernel, body: &mut Brep, data: &mut HealData<HealLoopHandle>) -> Result<()> {
    data.done_heal_op = HealerOpType::FixMoveseam;
    let editing = body.editing_enabled();
    body.set_editing_enabled(true);
    let mut lock = MarkLock::new(std::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
    let result = data.fix_split_edges_at_seam(k, body, &mut Marks::default(), &lock, HealerOpType::FixSplitedgeAtseam);
    body.set_editing_enabled(editing);
    lock.release(std::slice::from_mut(&mut k.context))?;
    result
}

fn observe_face_partition(name: &str) -> Result<()> {
    let mut k = Kernel::default();
    let (mut body, face) = build_case(&mut k, name)?;
    let (mut data, vertices) = prepare_stage2(&k, &mut body, face)?;
    data.done_heal_op = HealerOpType::FixSplitedgeAtseam;
    data.fix_split_face_at_seams(&mut k, &mut body, HealerOpType::FixSplitfaceAtseams)?;
    emit_topology(name, "face-split", &body)?;
    emit(name, "post-faces", findings(&k, &mut body, face)?);
    emit_new_vertices(name, "split-points", &body, &vertices)
}

fn emit_topology(name: &str, group: &str, body: &Brep) -> Result<()> {
    emit(name, group, [p1::faces(body, None)?.len(), p1::edges(body, None)?.len(),
        p1::vertices(body, None)?.len() - VOXEL_ANCHORS.len()]);
    Ok(())
}

fn emit_new_vertices(name: &str, group: &str, body: &Brep, vertices: &[solidcore::VertexId]) -> Result<()> {
    let mut points = Vec::new();
    for id in p1::vertices(body, None)? {
        if !vertices.contains(&id) {
            points.push(solidcore::topology::vertex::point(body, id)?);
        }
    }
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)).then(a.z.total_cmp(&b.z)));
    // Keep a count even in an empty row so the capture has a numeric observation.
    emit(name, group, std::iter::once(points.len() as f64).chain(points.into_iter().flat_map(|p| [p.x, p.y, p.z])));
    Ok(())
}

fn position(k: &Kernel, b: &Brep, f: FaceId) -> Result<Point3> {
    let surface = b.face(f)?.surface.as_ref().unwrap();
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    surface.evaluate_point(k, Point2::new(domain.u_interval().min(), domain.v_interval().min()))
}

fn findings(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<[u8; 3]> {
    let check = has_seam_problem_in_brep_mut::<HealLoopHandle>(k, b, f, HasSeamProblemOptions::default())?;
    let flag = |axis| match axis { SurfParamType::U => 1, SurfParamType::V => 2, SurfParamType::Both => 3, _ => 0 };
    Ok([flag(check.problem.crossed), flag(check.problem.missing), flag(check.problem.near_miss)])
}

fn build_case(k: &mut Kernel, name: &str) -> Result<(Brep, FaceId)> {
    if name == "planar" {
        let body = create_box(k, Vec3::ZERO, 2., 3., 4.)?;
        let face = p1::faces(&body, None)?[0];
        return Ok((body, face));
    }
    let torus = name == "torus-both";
    let mut surface = if torus {
        Surface::from(create_torus_surface(k, Vec3::ZERO, 5., 1.)?)
    } else {
        Surface::from(create_cylinder_surface(k, Vec3::ZERO, 2., 4.)?)
    };
    if name == "crossed-v" {
        surface.swap_uv(k)?;
    }
    let left = match name { "near-miss" => 0.000_01, "clear" => 0.1, _ => -45. };
    let mut loops: Vec<[(f64, f64); 4]> = vec![[(left, 1.), (45., 1.), (45., 3.), (left, 3.)]];
    if torus {
        loops[0] = [(-45., -45.), (45., -45.), (45., 45.), (-45., 45.)];
    } else if name == "crossed-hole" {
        loops.push([(15., 1.5), (15., 2.5), (30., 2.5), (30., 1.5)]);
    }
    let mut curves = Vec::new();
    let mut orientations = Vec::new();
    for corners in &loops {
        for i in 0..4 {
            let (u0, v0) = corners[i];
            let (u1, v1) = corners[(i + 1) % 4];
            if v0 == v1 {
                let center = if torus { Vec3::new(0.,0., f64::sin(v0.to_radians())) } else { Vec3::new(0.,0.,v0) };
                let radius = if torus { 5. + f64::cos(v0.to_radians()) } else { 2. };
                curves.push(Some(circle(k, center, Vec3::X, Vec3::Y, u0, u1, radius)?));
                orientations.push(orientation(u0 < u1));
            } else if torus {
                let (sin, cos) = u0.to_radians().sin_cos();
                let radial = Vec3::new(cos, sin, 0.);
                curves.push(Some(circle(k, 5. * radial, radial, Vec3::Z, v0, v1, 1.)?));
                orientations.push(orientation(v0 < v1));
            } else {
                let (sin, cos) = u0.to_radians().sin_cos();
                let a = Vec3::new(2. * cos, 2. * sin, v0);
                let b = Vec3::new(2. * cos, 2. * sin, v1);
                curves.push(Some(Curve::from(Line::from_points(a, b, 3))));
                orientations.push(OrientType::Same);
            }
        }
    }
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let input = FaceCurvesInput { loops: vec![4; loops.len()], curves_3d: Some(curves), orientations, ..Default::default() };
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    let region = body.infinite_region();
    let mut notify = ArenaNotifyState::new(&body);
    let face = make_face_with_curves(k, &mut body, region, input, surface, &domain, orientation(name != "crossed-v"), None,
        &|id| arena_identity(CacheObject::Face(id)), &mut notify.env(None))?.face.unwrap();
    Ok((body, face))
}

fn orientation(forward: bool) -> OrientType {
    if forward { OrientType::Same } else { OrientType::Opposite }
}

fn circle(k: &Kernel, center: Point3, x: Vec3, y: Vec3, a: f64, b: f64, radius: f64) -> Result<Curve> {
    let span = Extent1d::from_min_max(a.min(b), a.max(b));
    Ok(Curve::from(Ellipse::new_circle(k, center, x, y, span, radius, &EllipseOptions::default())?))
}

fn emit<T: std::fmt::Display>(name: &str, group: &str, values: impl IntoIterator<Item = T>) {
    print!("{name}-{group}");
    for value in values { print!("\t{value}"); }
    println!();
}
