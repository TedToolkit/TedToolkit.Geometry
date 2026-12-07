// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Kernel, Result, Vec3};
use solidcore::curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}};
use solidcore::geom::{extent1d::Extent1d, extent2d::Extent2d, tol::USE_DEFAULT, vector2d::Point2};
use solidcore::kernel::UpstreamFixes;
use solidcore::nurbs::{b_spline_surface::BSplineSurface, b_spline_surface_n_lib::p2::OrientType, math::CPoint,
    srf_basic, srf_tool::p1::insert_knots};
use solidcore::surface::surface::{Surface, SurfaceKind};
use solidcore::surface::{cone::Cone, torus::Torus};
use solidcore::topology::{brep::{p2::ArenaNotifyState, p3::new_brep, p7::{FaceCurvesInput, make_face_with_curves}, sheet::sheet_on},
    brep_cache::{CacheObject, arena_identity}, face::p4::upward_loopuses};
use solidcore_ops::{Body, session, stitch::{merge_faces, sew}};
use std::error::Error;

fn main() -> std::result::Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    for (key, end) in [("bilinear-safe", 1.9), ("bilinear-fold", 2.5)] {
        emit(&kernel, key, bilinear(1., 1.)?, bilinear(end, end)?, None)?;
    }
    emit(&kernel, "polynomial-adjacent", graph(0., 1., 0.)?, graph(1., 2., 0.)?, None)?;
    emit(&kernel, "polynomial-contained", graph(0., 1., 0.)?, graph(0., 2., 0.)?,
        Some(Extent2d::from_bounds(0.125, 0.25, 0.375, 0.75)))?;
    emit(&kernel, "polynomial-separated", graph(0., 1., 0.)?, graph(1., 2., 0.01)?, None)?;
    emit(&kernel, "rational-cylinder", cylinder(0., 1.)?, cylinder(1., 2.)?, None)?;
    for (key, lo, hi) in [("wrapped-cylinder", 270., 450.), ("cylinder-at-seam", 270., 360.),
        ("cylinder-contained-arc", 90., 270.),
        ("cylinder-rounded-crossing-endpoint", quarter_degrees(3.3), quarter_degrees(4.4)),
        ("cylinder-rounded-single-copy", quarter_degrees(3.3), quarter_degrees(3.7))] {
        let full = Surface::from(Cone::new_cylinder_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 2.,
            0., 360., 1., false, false, false));
        let patch = Surface::from(Cone::new_cylinder_bounded(Vec3::new(0., 0., 0.5), Vec3::X, Vec3::Y, 2.,
            lo, hi, 1., false, false, false));
        emit(&kernel, key, full, patch, None)?;
    }
    let torus = |lo, hi| Torus::new(&kernel, Vec3::ZERO, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(lo, lo, hi, hi), 5., 1., Default::default()).map(Surface::from);
    emit(&kernel, "wrapped-torus", torus(0., 360.)?, torus(270., 450.)?, None)?;
    emit(&kernel, "projective-adjacent", graph(0., 1., 0.)?, projective_graph(0., 0.5)?, None)?;
    emit(&kernel, "projective-separated", graph(0., 1., 0.)?, projective_graph(0.01, 0.5)?, None)?;
    emit(&kernel, "affine-rounded-adjacent", graph(0., 1., 0.)?, refine_u(graph(1., 2., 0.)?, &[0.3])?, None)?;
    emit(&kernel, "projective-rounded-adjacent", graph(0., 1., 0.)?,
        refine_u(projective_graph(0., 0.5)?, &[0.375, 0.5, 0.625])?, None)?;
    for (key, refined) in [("projective-wrapped-cylinder", false), ("projective-rounded-cylinder", true)] {
        let full = Surface::from(Cone::new_cylinder_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 2.,
            0., 360., 1., false, false, false));
        let patch = projective_wrapped_cylinder()?;
        emit(&kernel, key, full, if refined { refine_u(patch, &[0.125])? } else { patch }, None)?;
    }
    torus_face_merge()?;
    projective_face_merge()?;
    Ok(())
}

fn quarter_degrees(parameter: f64) -> f64 {
    let quarter = parameter.floor();
    let eighth = std::f64::consts::FRAC_PI_8;
    quarter * 90. + (2. * (((2. * (parameter - quarter) - 1.) * eighth.tan()).atan() + eighth)).to_degrees()
}

fn torus_face_merge() -> std::result::Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let full = Extent2d::from_bounds(0., 0., 360., 360.);
    let partial = Extent2d::from_bounds(270., 270., 450., 450.);
    let a = [(180., 270.), (270., 270.), (270., 315.), (180., 315.)];
    let b = [(270., 270.), (450., 270.), (450., 450.), (315., 450.), (315., 315.), (270., 315.)];
    let hole = [(375., 292.5), (375., 337.5), (420., 337.5), (420., 292.5)];

    for (suffix, keep_hole) in [("", false), ("-hole", true)] {
        let mut second_loops: Vec<&[(f64, f64)]> = vec![&b];
        if keep_hole {
            second_loops.push(&hole);
        }
        let first = torus_sheet(&mut k, full, &[&a])?;
        let second = torus_sheet(&mut k, partial, &second_loops)?;
        for (phase, retain) in [("merged", false), ("retained", true)] {
            let joined = sew(&[&first, &second], 1e-6)?.body;
            let (record, order) = joined.to_record()?;
            let keep: Vec<_> = record.edges.iter().enumerate().filter(|(_, edge)|
                edge.uses.len() == 2 && edge.uses[0].face != edge.uses[1].face).map(|(i, _)| i).collect();
            assert_eq!(keep.len(), 1);
            if !retain { observe_merge_body(&k, &format!("torus-sewn{suffix}"), &joined)?; }
            let result = merge_faces(joined, &order, if retain { &keep } else { &[] })?;
            observe_merge_body(&k, &format!("torus-{phase}{suffix}"), &result)?;
        }
    }
    Ok(())
}

fn projective_face_merge() -> std::result::Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let (a, _) = sheet_on(&mut k, graph(0., 1., 0.)?, 1e-6)?;
    let (b, _) = sheet_on(&mut k, projective_graph(0., 1.)?, 1e-6)?;
    let (a, b) = (Body::from_kernel(a), Body::from_kernel(b));
    for (key, retain) in [("projective-sheet-merged", false), ("projective-sheet-retained", true)] {
        let sewn = sew(&[&a, &b], 1e-6)?.body;
        let (record, order) = sewn.to_record()?;
        let shared: Vec<_> = record.edges.iter().enumerate().filter(|(_, edge)|
            edge.uses.len() == 2 && edge.uses[0].face != edge.uses[1].face).map(|(i, _)| i).collect();
        assert_eq!(shared.len(), 1);
        if !retain { observe_merge_body(&k, "projective-sheet-sewn", &sewn)?; }
        let result = merge_faces(sewn, &order, if retain { &shared } else { &[] })?;
        observe_merge_body(&k, key, &result)?;
    }
    Ok(())
}

fn torus_sheet(k: &mut Kernel, bounds: Extent2d, outlines: &[&[(f64, f64)]]) -> Result<Body> {
    let surface = Surface::from(Torus::new(k, Vec3::ZERO, Vec3::X, Vec3::Y, bounds, 5., 1., Default::default())?);
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let mut curves = Vec::new();
    let mut orientations = Vec::new();
    for outline in outlines {
        for (&(u0, v0), &(u1, v1)) in outline.iter().zip(outline.iter().cycle().skip(1)) {
            let (curve, from, to) = if v0 == v1 {
                let (sin, cos) = v0.to_radians().sin_cos();
                (Ellipse::new_circle(k, Vec3::new(0., 0., sin), Vec3::X, Vec3::Y,
                    Extent1d::from_min_max(u0.min(u1), u0.max(u1)), 5. + cos, &EllipseOptions::default())?, u0, u1)
            } else {
                let (sin, cos) = u0.to_radians().sin_cos();
                let radial = Vec3::new(cos, sin, 0.);
                (Ellipse::new_circle(k, radial * 5., radial, Vec3::Z,
                    Extent1d::from_min_max(v0.min(v1), v0.max(v1)), 1., &EllipseOptions::default())?, v0, v1)
            };
            curves.push(Some(Curve::from(curve)));
            orientations.push(if from < to { OrientType::Same } else { OrientType::Opposite });
        }
    }
    let input = FaceCurvesInput { loops: outlines.iter().map(|line| line.len()).collect(),
        curves_3d: Some(curves), orientations, ..Default::default() };
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    body.set_tolerance(1e-6);
    let region = body.infinite_region();
    let mut state = ArenaNotifyState::new(&body);
    assert!(make_face_with_curves(k, &mut body, region, input, surface, &domain, OrientType::Same, None,
        &|f| arena_identity(CacheObject::Face(f)), &mut state.env(None))?.face.is_some());
    body.refresh_cached_topology();
    Ok(Body::from_kernel(body))
}

fn observe_merge_body(k: &Kernel, key: &str, body: &Body) -> std::result::Result<(), Box<dyn Error>> {
    let [faces, edges, vertices] = body.counts()?;
    let solid = body.kernel();
    let loops: Vec<_> = solid.face_list().iter().map(|&face|
        upward_loopuses(&solid, face, false, None).map(|loops| loops.len())).collect::<Result<_>>()?;
    let mut internal = Vec::new();
    for &id in solid.edge_list() {
        let edge = solid.edge(id)?;
        if edge.edgeuses.len() != 4 { continue; }
        let curve = edge.curve.as_ref().unwrap();
        let start = curve.evaluate_point(k, edge.interval.min())?;
        let end = curve.evaluate_point(k, edge.interval.max())?;
        internal.push((start, end));
    }
    drop(solid);
    print!("{key}\t{faces}\t{edges}\t{vertices}\t{:.17e}\t{}", body.area(1e-8)?, internal.len());
    for (a, b) in internal {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", a.x, a.y, a.z, b.x, b.y, b.z);
    }
    for count in loops { print!("\t{count}"); }
    println!();
    Ok(())
}

fn bilinear(end: f64, end_knot: f64) -> Result<Surface> {
    let rows = [0., end].into_iter().map(|u| vec![CPoint::from_point(Vec3::new(u, 0., 0.)),
        CPoint::from_point(Vec3::new(u, 1. - u / 2., 0.))]).collect();
    spline(rows, 1, vec![0., 0., end_knot, end_knot], false)
}

fn graph(lo: f64, hi: f64, shift: f64) -> Result<Surface> {
    let rows = [(lo, lo * lo), ((lo + hi) / 2., lo * hi), (hi, hi * hi)]
        .into_iter().map(|(x, z)| vec![CPoint::from_point(Vec3::new(x, 0., z + shift)),
            CPoint::from_point(Vec3::new(x, 1., z + 0.2 * (1. + x) + shift))]).collect();
    spline(rows, 2, vec![0., 0., 0., 1., 1., 1.], false)
}

fn projective_graph(shift: f64, rate_v: f64) -> Result<Surface> {
    let rows = [(1., 1., 1.), (1.5, 2., 2.), (2., 4., 4.)].into_iter()
        .map(|(x, z, w)| {
            let upper = w * rate_v;
            vec![CPoint::new(x * w, 0., (z + shift) * w, w),
                CPoint::new(x * upper, upper, (z + 0.2 * (1. + x) + shift) * upper, upper)]
        }).collect();
    spline(rows, 2, vec![0., 0., 0., 1., 1., 1.], true)
}

fn projective_wrapped_cylinder() -> Result<Surface> {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let rows = [(0., -2., 1.), (2., -2., 1.5 * w), (2., 0., 2.25), (2., 2., 4.5 * w), (0., 2., 9.)]
        .into_iter().map(|(x, y, w)| vec![CPoint::new(x * w, y * w, 0.5 * w, w),
            CPoint::new(x * w, y * w, 1.5 * w, w)]).collect();
    spline(rows, 2, vec![0., 0., 0., 0.25, 0.25, 1., 1., 1.], true)
}

fn cylinder(lo: f64, hi: f64) -> Result<Surface> {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let rows = [(1., 0., 1.), (1., 1., w), (0., 1., 1.)].into_iter()
        .map(|(x, y, w)| vec![CPoint::new(x * w, y * w, lo * w, w),
            CPoint::new(x * w, y * w, hi * w, w)]).collect();
    spline(rows, 2, vec![0., 0., 0., 1., 1., 1.], true)
}

fn spline(rows: Vec<Vec<CPoint>>, degree: usize, knots: Vec<f64>, rational: bool) -> Result<Surface> {
    Ok(Surface::from(BSplineSurface::from_nurb(
        srf_basic::Surface::new(rows, degree, 1, knots, vec![0., 0., 1., 1.])?, rational)))
}

fn refine_u(surface: Surface, knots: &[f64]) -> Result<Surface> {
    let SurfaceKind::BSpline(form) = surface.kind() else { unreachable!("the fixture supplied a spline") };
    let refined = insert_knots(form.gw_nurb().unwrap(), knots, srf_basic::Direction::U)?;
    Ok(Surface::from(BSplineSurface::from_nurb(refined, false)))
}

fn emit(k: &Kernel, key: &str, mut first: Surface, second: Surface, window: Option<Extent2d>) -> Result<()> {
    let result = first.cover_coincident_surface_deferring_trims(k, &second, 1e-6, window.as_ref())?;
    print!("{key}\t{}\t{}", u8::from(result.success), u8::from(result.fold.is_some()));
    let kept = first.step_uv_domain();
    for value in [kept.min().x, kept.min().y, kept.max().x, kept.max().y] {
        print!("\t{value:.17e}");
    }
    if let Some(domain) = result.covered_step_domain {
        for value in [domain.min().x, domain.min().y, domain.max().x, domain.max().y, result.max_dist] {
            print!("\t{value:.17e}");
        }
        for uv in [domain.min(), domain.evaluate(0.5, 0.5), domain.max()] {
            let p = first.evaluate_step_point(k, Point2::new(uv.x, uv.y))?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
        }
    }
    println!();
    Ok(())
}
