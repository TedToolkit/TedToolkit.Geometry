// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::curve::curve::Curve;
use solidcore::error::EntityRef;
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::extent2d::Extent2d;
use solidcore::kernel::UpstreamFixes;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use solidcore::nurbs::crv_basic::Curve as NlCurve;
use solidcore::nurbs::geom::Rectangle;
use solidcore::nurbs::math::CPoint;
use solidcore::nurbs::srf_basic::Surface as NlSurface;
use solidcore::nurbs::srf_tool::p1::extract_patch;
use solidcore::query::face_normal_angle::normal_angle_interval;
use solidcore::surface::ball_patch::BallPatch;
use solidcore::surface::cone::Cone;
use solidcore::surface::sphere::Sphere;
use solidcore::surface::surf_of_extrusion::SurfOfExtrusion;
use solidcore::surface::surface::p2::SurfaceKind;
use solidcore::surface::surface::Surface;
use solidcore::surface::torus::{Torus, TorusOptions};
use solidcore::topology::brep::p3::new_brep;
use solidcore::topology::brep::sheet::{face_on, sheet_on};
use solidcore::topology::face::p1::set_surface;
use solidcore::topology::face::p2::faceuses;
use solidcore::{Brep, FaceId, Kernel, Point3, Vec3};
use std::error::Error;

fn emit(key: &str, ranges: &[[f64; 2]]) {
    print!("{key}");
    for [lo, hi] in ranges {
        print!("\t{lo:.17e}\t{hi:.17e}");
    }
    println!();
}

fn emit_uses(k: &Kernel, key: &str, b: &Brep, f: FaceId, d: Vec3) -> solidcore::Result<()> {
    let (Some(first), Some(second)) = faceuses(b, f)? else { panic!("sheet has two uses") };
    let a = normal_angle_interval(k, b, f, first, d)?;
    let b = normal_angle_interval(k, b, f, second, d)?;
    match (a, b) {
        (Some(a), Some(b)) => {
            let mut ranges = [a, b];
            ranges.sort_by(|a, b| (a[0] + a[1]).total_cmp(&(b[0] + b[1])));
            emit(key, &ranges);
        }
        (None, None) => emit(key, &[]),
        _ => panic!("{key}: one side alone was certified"),
    }
    Ok(())
}

fn paraboloid(rational: bool) -> NlSurface {
    let x = [-0.25, 0., 0.25];
    let z = [0.0625, -0.0625, 0.0625];
    let controls = (0..3).map(|i| (0..3).map(|j| {
        let w = if rational && (i == 1 || j == 1) { 1.3 } else { 1. };
        CPoint::weighted(Point3::new(x[i], x[j], z[i] + z[j]), w)
    }).collect()).collect();
    let knots = vec![0., 0., 0., 1., 1., 1.];
    NlSurface::new(controls, 2, 2, knots.clone(), knots).expect("biquadratic")
}

fn extrusion(k: &Kernel, swapped: bool) -> solidcore::Result<Surface> {
    let controls = vec![CPoint::weighted(Point3::new(-0.5, 0.25, 0.), 1.),
        CPoint::weighted(Point3::new(0., -0.25, 0.), 1.), CPoint::weighted(Point3::new(0.5, 0.25, 0.), 1.)];
    let curve = NlCurve::new(controls, 2, vec![0., 0., 0., 2., 2., 2.])?;
    let generator = Curve::from(BSplineCurve::from_nurb(curve, 3, false));
    let mut s = SurfOfExtrusion::new(k, generator, Point3::new(-0.5, 0.25, 0.), Vec3::Z,
        Extent2d::from_bounds(0., 0., 2., 1.), swapped)?;
    s.make_nurb(k)?;
    Ok(Surface::from(s))
}

fn window(k: &Kernel, s: &Surface, u: [f64; 2], v: [f64; 2]) -> solidcore::Result<Extent2d> {
    let uv = s.natural_uv_domain_with_nurb(k)?;
    let (a, b) = (uv.min(), uv.max());
    let x = |t| a.x + (b.x - a.x) * t;
    let y = |t| a.y + (b.y - a.y) * t;
    Ok(Extent2d::from_bounds(x(u[0]), y(v[0]), x(u[1]), y(v[1])))
}

fn sphere_piece(k: &Kernel, center: Point3, u: [f64; 2], v: [f64; 2]) -> solidcore::Result<BSplineSurface> {
    let mut s = Surface::from(Sphere::create_canonical(k, &Axis2Placement::new(center, Vec3::X, Vec3::Y), 1.5)?);
    for (axis, [lo, hi]) in [(SurfParamType::U, u), (SurfParamType::V, v)] {
        let bx = s.natural_uv_domain_with_nurb(k)?;
        let (a, b) = if axis == SurfParamType::U { (bx.min().x, bx.max().x) } else { (bx.min().y, bx.max().y) };
        if hi < 1. {
            s = s.split_at(k, a + hi * (b - a), axis)?.0;
        }
        if lo > 0. {
            s = s.split_at(k, a + lo * (b - a), axis)?.1;
        }
    }
    match s.kind() {
        SurfaceKind::BSpline(net) => Ok(net.copy()),
        _ => panic!("a sphere piece must be a spline"),
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    solidcore_ops::session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let body = solidcore_ops::make_box([0.; 3], [1., 2., 3.])?;
    let (_, order) = body.to_record()?;
    let top = (0..order.faces.len()).find(|&id| body.face_plane_normal(&order, id).unwrap()
        .is_some_and(|normal| normal.value[2] > 0.99)).expect("top");
    for (name, d) in [("plane-aligned", [0., 0., 2.]), ("plane-across", [1., 0., 0.]), ("plane-away", [0., 0., -1.]), ("plane-zero", [0.; 3])] {
        let interval: Vec<_> = body.face_normal_angle_interval(&order, top, d)?.into_iter().collect();
        emit(name, &interval);
    }
    assert!(body.face_normal_angle_interval(&order, top, [f64::NAN, 0., 0.]).is_err());
    assert!(body.face_normal_angle_interval(&order, order.faces.len(), [0., 0., 1.]).is_err());
    for (key, whole) in [("whole-cylinder", solidcore_ops::make_cylinder([0.; 3], 5., 20.)?),
        ("whole-sphere", solidcore_ops::make_sphere([0.; 3], 5.)?)] {
        let (_, order) = whole.to_record()?;
        let mut count = 0;
        for face in 0..order.faces.len() {
            if whole.face_plane_normal(&order, face)?.is_none() {
                assert!(whole.face_normal_angle_interval(&order, face, [1., 0., 0.])?.is_none());
                count += 1;
            }
        }
        assert!(count > 0);
        emit(key, &[]);
    }

    for (name, rational, d) in [("paraboloid-up", false, Vec3::Z), ("paraboloid-across", false, Vec3::X),
        ("rational-net", true, Vec3::Z)] {
        let (b, f) = sheet_on(&mut k, BSplineSurface::from_nurb(paraboloid(rational), false).into(), 1e-6)?;
        emit_uses(&k, name, &b, f, d)?;
    }
    let source = paraboloid(false);
    let cut = extract_patch(&source, Rectangle::new(0.25, 0.75, 0.25, 0.75))?;
    let (mut b, f) = sheet_on(&mut k, BSplineSurface::from_nurb(cut, false).into(), 1e-6)?;
    let owner = b.owner_identity(EntityRef::Face(f));
    set_surface(&mut k, &mut b, f, owner, BSplineSurface::from_nurb(source, false).into(), true)?;
    b.face_mut(f)?.uv_domain = Extent2d::from_bounds(0., 0., 1., 1.);
    emit_uses(&k, "paraboloid-trimmed", &b, f, Vec3::Z)?;
    for (name, swapped) in [("extrusion", false), ("extrusion-swapped", true)] {
        let s = extrusion(&k, swapped)?;
        let (b, f) = sheet_on(&mut k, s, 1e-6)?;
        emit_uses(&k, name, &b, f, Vec3::Y)?;
    }

    let frame = Axis2Placement::new(Point3::ZERO, Vec3::X, Vec3::Y);
    let cylinder = Surface::from(Cone::create_canonical_bounded_cylinder(&k, &frame, 8., 0., 24., 1.)?);
    let cone = Surface::from(Cone::create_canonical_with_semi_angle(&k, &frame, 8., 6., Some(1.), false, false)?);
    let torus = Surface::from(Torus::create_canonical(&k, &frame, 4., 1.5, TorusOptions::default(), None)?);
    let sphere = Surface::from(Sphere::create_canonical(&k, &frame, 5.)?);
    for (name, s, u, v, d) in [
        ("cylinder", cylinder, [0., 1.], [0., 1.], Vec3::Y),
        ("cone", cone, [0., 0.06], [0., 1.], Vec3::Y),
        ("ring-torus", torus, [0., 0.025], [0., 0.04], Vec3::Z),
        ("sphere", sphere, [0., 0.06], [0.45, 0.55], Vec3::Z),
    ] {
        let uv = window(&k, &s, u, v)?;
        let mut b = new_brep(&mut k, 1e-6, 1e-6)?;
        let f = face_on(&mut k, &mut b, s, &uv)?;
        b.refresh_cached_topology();
        emit_uses(&k, name, &b, f, d)?;
    }

    let c = Point3::new(0.5, -1., 2.);
    let cap = sphere_piece(&k, c, [0.25, 0.5], [0.8, 1.0])?;
    let s = Surface::from(BallPatch::create(&cap, c, 1.5)?);
    let (b, f) = sheet_on(&mut k, s, 1e-6)?;
    emit_uses(&k, "ball-cap", &b, f, Vec3::Z)?;
    let s = Surface::from(BallPatch::create(&cap, c + Vec3::new(0.1, 0., 0.), 1.5)?);
    let (b, f) = sheet_on(&mut k, s, 1e-6)?;
    emit_uses(&k, "ball-wrong-center", &b, f, Vec3::Z)?;
    let (b, f) = sheet_on(&mut k, Surface::from(cap), 1e-6)?;
    emit_uses(&k, "spline-pole", &b, f, Vec3::Z)?;
    Ok(())
}
