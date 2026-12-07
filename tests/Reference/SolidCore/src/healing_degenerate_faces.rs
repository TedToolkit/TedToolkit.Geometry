// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the boundary-only scan and released-topology cleanup in heal/heal_data/p2.rs and p3.rs.

use solidcore::{
    Brep, EntityRef, Kernel, Point3, Result, Vec3,
    curve::curve::Curve,
    geom::{extent1d::Extent1d, extent2d::Extent2d, tol::USE_DEFAULT},
    heal::{face_props::HealerOpType, heal_data::p2::HealData},
    nurbs::{b_spline_surface::BSplineSurface, b_spline_surface_n_lib::p2::OrientType,
        math::CPoint, srf_basic::Surface as NurbSurface},
    primitive::{api_curves::create_line_segment, api_primitives::create_sphere, api_trim_ops::create_planar_faces},
    surface::surface::Surface,
    topology::{
        FaceId,
        brep::{p1, p2::ArenaNotifyState, p3::{edit_brep, new_brep},
            p5::{StitchAndOrientOptions, create_wire_edge_from_curve, stitch_and_orient_reported},
            p8::{FaceBuildEnv, create_planar_faces_with_3d_curves}, p9::make_shell_vertex},
        brep_cache::{CacheObject, arena_identity},
        brep_constructor::BrepConstructor,
        face,
        shell::ShellMembers,
        topology_traverser::Marks,
    },
};

fn main() -> Result<()> {
    for case in ["ordinary", "thin-sheet", "thin-split", "mixed", "shared-edge", "point-loop", "sphere"] {
        let mut kernel = Kernel::default();
        let (mut body, thin) = make_case(&mut kernel, case)?;
        body.set_tolerance(0.025);
        for face in thin {
            for edge in face::p4::edges(&body, face, None, false, None)? {
                body.edge_mut(edge)?.tolerance = 0.02;
            }
        }
        let faces = p1::faces(&body, None)?;
        let vertices = p1::vertices(&body, None)?;
        let edges = p1::edges(&body, None)?;
        emit(case, "before", counts(&mut kernel, &body)?);
        let mut healer = HealData::<EntityRef>::with_targets(&vertices, &edges, &faces);
        healer.cache_degen_faces(&kernel, &mut body, HealerOpType::CacheDegenFaces)?;
        let mut anchors = Vec::new();
        for &id in &healer.bad_face_props_degen_faces.prob_array {
            let face = healer.face_props.get(id).unwrap().props.face.unwrap();
            let first = face::p4::vertices(&body, face, None, false, None)?.into_iter()
                .map(|v| body.vertex(v).unwrap().point)
                .min_by(compare).unwrap();
            anchors.push(first);
        }
        emit_points(case, "candidates", anchors);
        healer.fix_degen_faces(&mut kernel, &mut body, HealerOpType::FixDegenFaces)?;
        emit(case, "after", counts(&mut kernel, &body)?);
        let remaining = p1::vertices(&body, None)?.into_iter()
            .map(|v| body.vertex(v).map(|v| v.point)).collect::<Result<Vec<_>>>()?;
        emit_points(case, "positions", remaining);
    }
    Ok(())
}

fn make_case(kernel: &mut Kernel, case: &str) -> Result<(Brep, Vec<FaceId>)> {
    match case {
        "ordinary" | "thin-sheet" | "thin-split" => {
            let width = if case == "ordinary" { 1. } else { 0.01 };
            let body = create_planar_faces(kernel, &rectangle(Vec3::ZERO, width, case == "thin-split")?)?;
            let thin = if case == "ordinary" { Vec::new() } else { p1::faces(&body, None)? };
            Ok((body, thin))
        }
        "mixed" | "shared-edge" => {
            let mut body = new_brep(kernel, USE_DEFAULT, USE_DEFAULT)?;
            let first = append_panel(kernel, &mut body, Vec3::ZERO, 0.01, false)?;
            let mut thin = vec![first];
            if case == "shared-edge" {
                append_panel(kernel, &mut body, 0.01 * Vec3::Y, 1., false)?;
                stitch_and_orient_reported(kernel, &mut body, &StitchAndOrientOptions::default())?;
                assert_eq!(p1::edges(&body, None)?.len(), 7);
            } else {
                append_panel(kernel, &mut body, 6. * Vec3::X, 1., false)?;
                thin.push(append_panel(kernel, &mut body, 12. * Vec3::X, 0.01, true)?);
                let line = create_line_segment(20. * Vec3::X, 21. * Vec3::X)?;
                create_wire_edge_from_curve(kernel, &mut body, Curve::from(line), Extent1d::from_min_max(0., 1.))?;
                edit_brep(kernel, &mut body, |_, b, scope|
                    make_shell_vertex(b, None, 23. * Vec3::X, scope.env).map(|_| ()))?;
            }
            Ok((body, thin))
        }
        "point-loop" => Ok((point_face(kernel)?, Vec::new())),
        "sphere" => Ok((create_sphere(kernel, Vec3::ZERO, 2.)?, Vec::new())),
        _ => unreachable!(),
    }
}

fn rectangle(origin: Point3, width: f64, split: bool) -> Result<Vec<Curve>> {
    let mut corners = vec![origin];
    if split { corners.push(origin + Vec3::X * 1.5); }
    corners.extend([origin + Vec3::X * 4., origin + Vec3::new(4., width, 0.), origin + Vec3::Y * width]);
    (0..corners.len()).map(|i| create_line_segment(corners[i], corners[(i + 1) % corners.len()]).map(Curve::from)).collect()
}

fn append_panel(kernel: &mut Kernel, b: &mut Brep, origin: Point3, width: f64, split: bool) -> Result<FaceId> {
    let curves = rectangle(origin, width, split)?;
    let region = b.infinite_region();
    let mut state = ArenaNotifyState::new(b);
    let mut notify = state.env(None);
    let mut marks = Marks::default();
    let identity = |face| arena_identity(CacheObject::Face(face));
    let mut env = FaceBuildEnv { env: &mut notify, marks: &mut marks, this_face: &identity };
    let faces = create_planar_faces_with_3d_curves(kernel, b, region, &curves, 1e-7, &mut env)?;
    assert_eq!(faces.len(), 1);
    Ok(faces[0])
}

fn point_face(kernel: &mut Kernel) -> Result<Brep> {
    let net = (0..2).map(|i| (0..2).map(|j| CPoint::new(f64::from(i), f64::from(j), 0., 1.)).collect()).collect();
    let knots = vec![0., 0., 1., 1.];
    let spline = NurbSurface::new(net, 1, 1, knots.clone(), knots)?;
    let mut builder = BrepConstructor::new();
    builder.start_brep(kernel, 2.)?;
    builder.start_shell()?;
    builder.start_face(OrientType::Same)?;
    builder.start_and_end_single_vertex_loop(Vec3::ZERO)?;
    builder.set_face_surface(Surface::from(BSplineSurface::from_nurb(spline, false)), &Extent2d::from_bounds(0., 0., 1., 1.))?;
    builder.end_face()?;
    builder.end_shell(kernel, false)?;
    builder.end_brep()
}

fn counts(kernel: &mut Kernel, body: &Brep) -> Result<[usize; 7]> {
    let shells = p1::shells(kernel, body, None)?;
    let points = shells.iter().filter(|&&id| matches!(body.shell(id).unwrap().members, ShellMembers::Vertexuse(_))).count();
    Ok([p1::faces(body, None)?.len(), p1::edges(body, None)?.len(), p1::vertices(body, None)?.len(),
        p1::wire_edges(body, None)?.len(), points, shells.len(), p1::regions(body, None)?.len()])
}

fn compare(a: &Point3, b: &Point3) -> std::cmp::Ordering {
    a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)).then(a.z.total_cmp(&b.z))
}

fn emit_points(case: &str, name: &str, mut points: Vec<Point3>) {
    points.sort_by(compare);
    emit(case, name, points.into_iter().flat_map(|p| [p.x, p.y, p.z]));
}

fn emit<T: std::fmt::Display>(case: &str, name: &str, values: impl IntoIterator<Item = T>) {
    print!("{case}-{name}");
    for value in values { print!("\t{value}"); }
    println!();
}
