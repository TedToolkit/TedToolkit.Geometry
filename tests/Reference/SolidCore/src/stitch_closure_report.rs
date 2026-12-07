// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar stitch report regressions in issue_2975_stitch_gap_report.rs.

use solidcore::{
    Brep, FaceId, Kernel, Result,
    curve::{
        conic::{Conic, ConicType}, curve::Curve, ellipse::{Ellipse, EllipseOptions},
        hyperbola::Hyperbola, line::Line, parabola::Parabola,
    },
    geom::{extent1d::Extent1d, extent2d::Extent2d, tol::USE_DEFAULT},
    heal::stitch::{p1::{DefaultStitchCallback, Stitch}, p2::{ClosedGap, ClosedGapKind, MinGapRequest}},
    math::{Point2, Vec3},
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as Nurb, math::CPoint},
    surface::{cone::Cone, plane::Plane, surface::Surface},
    topology::{
        brep::{
            p2::ArenaNotifyState,
            p3::new_brep,
            p5::{StitchAndOrientOptions, stitch_and_orient_reported},
            p8::{FaceBuildEnv, create_face_from_surface, create_planar_faces_with_3d_curves},
        },
        brep_cache::{CacheObject, arena_identity},
        edge,
        topology_traverser::Marks,
    },
};

mod stitch_wr591;

fn main() -> Result<()> {
    let gap = 1e-5;
    let mut k = Kernel::default();
    for (name, x, y) in [("offset", 1. + gap, 0.), ("exact", 1., 0.), ("partial", 0.5, 1. + gap)] {
        let mut b = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
        add_square(&mut k, &mut b, 0., 0.)?;
        add_square(&mut k, &mut b, x, y)?;
        emit(&mut k, &mut b, name)?;
    }

    let mut b = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
    for z in [0., 1. + gap] {
        let cone = Cone::new_cylinder_bounded(
            Vec3::new(0., 0., z), Vec3::X, Vec3::Y, 2., 0., 180., 1., false, false, true,
        );
        let surface = Surface::from(cone);
        let domain = surface.natural_uv_domain_with_nurb(&k)?;
        add_surface(&mut k, &mut b, surface, &domain)?;
    }
    emit(&mut k, &mut b, "cylinder")?;

    let mut b = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
    let points = [
        Vec3::new(0., gap, 0.), Vec3::new(gap, 0., 0.), Vec3::X,
        Vec3::new(1., 1., 0.), Vec3::Y,
    ];
    let curves: Vec<_> = (0..points.len())
        .map(|i| Curve::from(Line::from_points(points[i], points[(i + 1) % points.len()], 3)))
        .collect();
    add_planar(&mut k, &mut b, &curves)?;
    emit(&mut k, &mut b, "squeeze")?;

    for (suffix, distance) in [("in", 0.00055), ("out", 0.00065)] {
        local_vertex(&mut k, suffix, distance)?;
        local_edge(&mut k, suffix, distance)?;
        local_split(&mut k, suffix, distance)?;
    }

    let offset = 1e-6;
    for kind in ["hyperbola", "parabola", "ellipse"] {
        let make = |dx| -> Result<Curve> {
            let at = Vec3::new(dx, 0., 0.);
            let u = Extent1d::from_min_max(-1., 1.);
            Ok(match kind {
                "hyperbola" => Hyperbola::new(at, Vec3::X, Vec3::Y, u, 2., 1., 3).into(),
                "parabola" => Parabola::new(at, Vec3::X, Vec3::Y, u, 0.5, 3).into(),
                _ => Ellipse::new(&k, at, Vec3::X, Vec3::Y, Extent1d::from_min_max(-60., 60.),
                    2., 1., &EllipseOptions::default())?.into(),
            })
        };
        let (first, second) = (make(0.)?, make(-offset)?);
        add_arc_faces(&mut k, first, second, kind)?;
    }

    let mut b = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
    let conic = |dx| {
        let mut curve = Conic::new(ConicType::Ellipse, 2., 1.);
        curve.transform_2d(0., Point2::new(dx, 0.));
        Curve::from(curve)
    };
    add_planar(&mut k, &mut b, &[conic(0.)])?;
    let mut boundary = polygon(&[
        Vec3::new(-5., -5., 0.), Vec3::new(5., -5., 0.),
        Vec3::new(5., 5., 0.), Vec3::new(-5., 5., 0.),
    ]);
    boundary.push(conic(-offset));
    add_planar(&mut k, &mut b, &boundary)?;
    set_zones(&mut b, 2e-5, 2e-5)?;
    emit(&mut k, &mut b, "conic-disc")?;

    common_edges(&mut k)?;
    for (index, order) in [[0, 2, 1, 3], [1, 3, 2, 0], [0, 2, 3, 1]].into_iter().enumerate() {
        radial_pairs(&mut k, index, order)?;
    }
    stitch_wr591::capture(&mut k)?;
    Ok(())
}

fn add_planar(k: &mut Kernel, b: &mut Brep, curves: &[Curve]) -> Result<FaceId> {
    let region = b.infinite_region();
    let mut state = ArenaNotifyState::new(b);
    let mut env = state.env(None);
    let mut marks = Marks::default();
    let this_face = |face| arena_identity(CacheObject::Face(face));
    let mut fenv = FaceBuildEnv { env: &mut env, marks: &mut marks, this_face: &this_face };
    let faces = create_planar_faces_with_3d_curves(k, b, region, curves, 1e-7, &mut fenv)?;
    assert_eq!(faces.len(), 1);
    Ok(faces[0])
}

fn radial_pairs(k: &mut Kernel, index: usize, order: [usize; 4]) -> Result<()> {
    let mut b = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    let directions = [Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y];
    let top = 2. * Vec3::Z;
    let mut faces = Vec::new();
    for id in order {
        let d = directions[id];
        let face = add_planar(k, &mut b, &polygon(&[Vec3::ZERO, d, d + top, top]))?;
        faces.push((face, id));
    }
    emit(k, &mut b, &format!("radial-{index}"))?;
    let mut pairs = Vec::new();
    for &id in b.edge_list() {
        let uses = edge::faces(&b, id, None)?;
        if uses.len() == 2 {
            let side = |face| faces.iter().find(|entry| entry.0 == face).unwrap().1;
            let (a, z) = (side(uses[0]), side(uses[1]));
            pairs.push(10 * a.min(z) + a.max(z));
        }
    }
    pairs.sort_unstable();
    assert!(matches!(pairs.as_slice(), [1, 23] | [3, 12]));
    println!("radial-{index}-pairs\t{}\t{}", pairs[0], pairs[1]);
    Ok(())
}

fn common_edges(k: &mut Kernel) -> Result<()> {
    let gap = 0.00055;
    let a = Vec3::ZERO;
    let z = Vec3::new(gap, 0., 0.);
    for name in ["common-short", "common-disabled", "common-long", "common-double", "common-manifold"] {
        let mut b = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
        if name == "common-double" {
            add_planar(k, &mut b, &[
                quadratic(a, Vec3::new(gap / 2., -0.0003, 0.), z)?,
                quadratic(z, Vec3::new(gap / 2., 0.0003, 0.), a)?,
            ])?;
        } else if name == "common-manifold" {
            add_planar(k, &mut b, &polygon(&[a, z, Vec3::Y]))?;
            add_planar(k, &mut b, &polygon(&[z, a, -Vec3::Y]))?;
            let initial = stitch_and_orient_reported(k, &mut b, &StitchAndOrientOptions::default())?;
            assert!(initial.iter().any(|c| matches!(c.kind, ClosedGapKind::Edge { .. })));
        } else {
            let mut curves = polygon(&[a, z, Vec3::X, Vec3::new(1., 1., 0.), Vec3::Y]);
            if name == "common-long" {
                curves[0] = quadratic(a, Vec3::new(0., -0.5, 0.), z)?;
            }
            add_planar(k, &mut b, &curves)?;
        }
        set_zones(&mut b, 0.0003, 1e-5)?;
        let mut callback = DefaultStitchCallback;
        let mut stitch = Stitch::new(&mut callback, 2e-5, false, false);
        stitch.split_edges_with_vertices = false;
        stitch.squeeze_small_edges = name != "common-disabled";
        stitch.report_gaps = Some(Vec::new());
        stitch.do_stitching(k, &mut b, None, None, MinGapRequest::default())?;
        emit_report(&mut b, name, &stitch.report_gaps.unwrap())?;
    }
    Ok(())
}

fn quadratic(a: Vec3, b: Vec3, c: Vec3) -> Result<Curve> {
    let points = [a, b, c].into_iter().map(|p| CPoint::new(p.x, p.y, p.z, 1.)).collect();
    let data = Nurb::new(points, 2, vec![0., 0., 0., 1., 1., 1.])?;
    Ok(Curve::from(BSplineCurve::from_nurb(data, 3, false)))
}

fn polygon(points: &[Vec3]) -> Vec<Curve> {
    (0..points.len())
        .map(|i| Curve::from(Line::from_points(points[i], points[(i + 1) % points.len()], 3)))
        .collect()
}

fn add_arc_faces(k: &mut Kernel, first: Curve, second: Curve, name: &str) -> Result<()> {
    let mut b = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    let first_interval = first.natural_interval();
    let second_interval = second.natural_interval();
    let a = first.evaluate_point(k, first_interval.min())?;
    let b1 = first.evaluate_point(k, first_interval.max())?;
    let c = second.evaluate_point(k, second_interval.min())?;
    let d = second.evaluate_point(k, second_interval.max())?;
    add_planar(k, &mut b, &[first, Line::from_points(b1, a, 3).into()])?;
    let e = Vec3::new(-10., d.y, 0.);
    let f = Vec3::new(-10., c.y, 0.);
    add_planar(k, &mut b, &[
        second, Line::from_points(d, e, 3).into(),
        Line::from_points(e, f, 3).into(), Line::from_points(f, c, 3).into(),
    ])?;
    set_zones(&mut b, 2e-5, 2e-5)?;
    emit(k, &mut b, name)
}

fn local_vertex(k: &mut Kernel, suffix: &str, gap: f64) -> Result<()> {
    let mut b = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    add_square(k, &mut b, 0., 0.)?;
    add_square(k, &mut b, 1. + gap, 0.)?;
    set_zones(&mut b, 0.0003, 0.0004)?;
    emit(k, &mut b, &format!("local-vertex-{suffix}"))
}

fn local_edge(k: &mut Kernel, suffix: &str, gap: f64) -> Result<()> {
    let mut b = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    for x in [0., 1.] {
        add_planar(k, &mut b, &polygon(&[
            Vec3::new(x, 0., 0.), Vec3::new(x + 1., 0., 0.),
            Vec3::new(x + 1., 1., 0.), Vec3::new(x, 1., 0.),
        ]))?;
    }
    set_zones(&mut b, 1e-5, 0.0003)?;
    let mut seams = 0;
    for e in b.edge_list().to_vec() {
        let record = b.edge_mut(e)?;
        let curve = record.curve.as_ref().unwrap();
        let a = curve.evaluate_point(k, record.interval.min())?;
        let z = curve.evaluate_point(k, record.interval.max())?;
        if (a.x - 1.).abs() < 1e-12 && (z.x - 1.).abs() < 1e-12 {
            seams += 1;
            if seams == 2 {
                let lift = solidcore::geom::axis2_placement::Axis2Placement::new(Vec3::new(0., 0., gap), Vec3::X, Vec3::Y);
                record.curve.as_mut().unwrap().transform(k, &lift, None)?;
            }
        }
    }
    assert_eq!(seams, 2);
    emit(k, &mut b, &format!("local-edge-{suffix}"))
}

fn local_split(k: &mut Kernel, suffix: &str, gap: f64) -> Result<()> {
    let mut b = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    let d = gap / 2f64.sqrt();
    add_planar(k, &mut b, &polygon(&[Vec3::ZERO, 2. * Vec3::X, 2. * Vec3::Y]))?;
    add_planar(k, &mut b, &polygon(&[
        Vec3::new(1. + d, 1. + d, 0.), Vec3::new(1.3, 1.4, 0.), Vec3::new(1.4, 1.3, 0.),
    ]))?;
    set_zones(&mut b, 0.0004, 0.0002)?;
    emit(k, &mut b, &format!("local-split-{suffix}"))
}

fn set_zones(b: &mut Brep, vertex_zone: f64, edge_zone: f64) -> Result<()> {
    b.refresh_cached_topology();
    for v in b.vertex_list().to_vec() {
        b.vertex_mut(v)?.tolerance = vertex_zone;
    }
    for e in b.edge_list().to_vec() {
        b.edge_mut(e)?.tolerance = edge_zone;
    }
    Ok(())
}

fn add_square(k: &mut Kernel, b: &mut Brep, x: f64, y: f64) -> Result<()> {
    let surface = Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z));
    let domain = Extent2d::from_points(Point2::new(x, y), Point2::new(x + 1., y + 1.));
    add_surface(k, b, surface, &domain)
}

fn add_surface(k: &mut Kernel, b: &mut Brep, surface: Surface, domain: &Extent2d) -> Result<()> {
    let mut state = ArenaNotifyState::new(b);
    let mut env = state.env(None);
    let mut marks = Marks::default();
    let this_face = |face| arena_identity(CacheObject::Face(face));
    let mut fenv = FaceBuildEnv { env: &mut env, marks: &mut marks, this_face: &this_face };
    create_face_from_surface(k, b, Some(surface), domain, &mut fenv)?;
    Ok(())
}

fn emit(k: &mut Kernel, b: &mut Brep, name: &str) -> Result<()> {
    let closures = stitch_and_orient_reported(k, b, &StitchAndOrientOptions::default())?;
    emit_report(b, name, &closures)
}

fn emit_report(b: &mut Brep, name: &str, closures: &[ClosedGap]) -> Result<()> {
    print!("{name}");
    for closure in closures {
        let kind = match closure.kind {
            ClosedGapKind::Vertex { .. } => 0,
            ClosedGapKind::Edge { .. } => 1,
            ClosedGapKind::Squeezed { .. } => 2,
            ClosedGapKind::Split { .. } => 3,
        };
        print!("\t{kind}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            closure.gap, closure.tolerance_before, closure.tolerance_after, closure.growth);
    }
    println!();
    b.refresh_cached_topology();
    let mut lamina = 0;
    for &id in b.edge_list() {
        if edge::is_lamina(b, id)? {
            lamina += 1;
        }
    }
    println!("{name}-topology\t{}\t{}\t{}\t{lamina}", b.vertex_list().len(), b.edge_list().len(), b.face_list().len());
    Ok(())
}
