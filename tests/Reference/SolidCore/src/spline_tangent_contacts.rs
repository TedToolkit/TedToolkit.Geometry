// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

#![allow(dead_code, unused_imports)] // The reference compiles the solver with its unchanged helpers.

use solidcore::curve::curve::Curve;
use solidcore::geom::vector3d::Point3;
use solidcore::geom::extent3d::Extent3d;
use solidcore::intersect::surface_intersector::SrfIndex;
use solidcore::intersect::surface_intersector::{SurfaceIntersector, p2::TsectCurves};
use solidcore::nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::{BSplineSurface, BSplineSurfaceForm},
    math::{CPoint, NOW, NOZ}, srf_basic::Surface as NurbSurface};
use solidcore::surface::surface::p2::TsectCurveType;

include!(concat!(env!("OUT_DIR"), "/tangent_contacts.rs"));

mod tangent_curve_pass {
    include!(concat!(env!("OUT_DIR"), "/tangent_curve_pass.rs"));
}
use tangent_curve_pass::{add_tangent_nodes, find_tangent_curves};
include!(concat!(env!("OUT_DIR"), "/tangent_self_domain_guard.rs"));
include!(concat!(env!("OUT_DIR"), "/self_intersection_ribbons.rs"));

mod boundary_reconciliation {
    use super::*;
    use solidcore::blend::blend_corner::on_face::{bezier_pieces, pieces_rounding, Hom};
    use solidcore::intersect::surface_intersector::TsectPnt;
    use solidcore::nurbs::math::gamma;
    use super::tangent_curve_pass::remove_curve;

    const OP_ALONG: &str = "geometry-reference::boundary_reconciliation";

    struct BoundaryPass<'s> {
        base: SurfaceIntersector<'s>,
        deferred_touching: Vec<DeferredTouching>,
    }

    impl<'s> std::ops::Deref for BoundaryPass<'s> {
        type Target = SurfaceIntersector<'s>;
        fn deref(&self) -> &Self::Target { &self.base }
    }

    include!(concat!(env!("OUT_DIR"), "/boundary_reconciliation.rs"));

    pub(super) fn capture(k: &Kernel, full: Extent2d) -> Result<()> {
        use solidcore::nurbs::crv_basic::Curve as Net;

        let floor = boundary_patch(|u, v| Point3::new(u, v, 0.));
        let wall = boundary_patch(|u, v| Point3::new(u, 0.5, v));
        let mut base = SurfaceIntersector::new(k, &floor, &full, &wall, &full, false)?;
        let tol = 1e-6;
        base.this_approx_tol_3d = tol;
        let mut pass = BoundaryPass { base, deferred_touching: Vec::new() };
        let a = Point3::new(0.2, 0.5, 0.);
        let line = |start: Point3, end: Point3| {
            let points = [start, end].map(|p| CPoint::new(p.x, p.y, p.z, NOW));
            Curve::from(BSplineCurve::from_nurb(Net::new(points.to_vec(), 1, vec![0., 0., 1., 1.]).unwrap(), 3, false))
        };
        let wave = |z: [f64; 4]| {
            let points = (0..4).map(|i| CPoint::new(0.2 + 0.1 * i as f64 / 3., 0.5, z[i], NOW)).collect();
            Curve::from(BSplineCurve::from_nurb(Net::new(points, 3, vec![0., 0., 0., 0., 1., 1., 1., 1.]).unwrap(), 3, false))
        };
        let boundary = line(Point3::new(0., 0.5, 0.), Point3::new(1., 0.5, 0.));
        for (name, curve, kind, gap) in [
            ("deferred-nothing-traced", None, TsectCurveType::Crossing, 0.),
            ("deferred-crossing-along", Some(line(a, Point3::new(0.3, 0.5, 0.5 * tol))), TsectCurveType::Crossing, 0.),
            ("deferred-near-tangent-reversed", Some(line(Point3::new(0.3, 0.5, 0.5 * tol), a)), TsectCurveType::NearTangent, 0.),
            ("deferred-tangent-retained", Some(line(a, Point3::new(0.3, 0.5, 0.5 * tol))), TsectCurveType::Tangent, 0.),
            ("deferred-curved-excursion", Some(wave([0., 64. * tol / 6., -64. * tol / 6., 0.])), TsectCurveType::Crossing, 0.),
            ("deferred-curved-along", Some(wave([0., 0.4 * tol, -0.4 * tol, 0.])), TsectCurveType::Crossing, 0.),
            ("deferred-past-edge-end", Some(line(a, Point3::new(1.2, 0.5, 0.))), TsectCurveType::Crossing, 0.),
            ("deferred-gap-refused", None, TsectCurveType::Crossing, 2. * tol),
        ] {
            let mut point = TsectPnt::new();
            *point.srf_pos_mut(SrfIndex::First) = a;
            *point.srf_pos_mut(SrfIndex::Second) = Point3::new(a.x, a.y, gap);
            *point.uv_pos_mut(SrfIndex::First) = Point2::new(0.2, 0.5);
            *point.uv_pos_mut(SrfIndex::Second) = Point2::new(0.2, 0.);
            pass.deferred_touching = vec![DeferredTouching { point: Point3::new(a.x, a.y, gap / 2.), tsp: point, boundary: boundary.clone() }];
            let mut out = TsectCurves::default();
            if let Some(curve) = curve {
                out.curves_3d.push(curve);
                out.uv_curves[0].push(line(Point3::new(0.2, 0.5, 0.), Point3::new(0.3, 0.5, 0.)));
                out.uv_curves[1].push(line(Point3::new(0.2, 0., 0.), Point3::new(0.3, 0., 0.)));
                out.curve_types.push(kind);
                out.deviations.push(0.);
            }
            pass.add_deferred_touching_points(k, &mut out)?;
            let touches = out.curve_types.iter().filter(|ty| **ty == TsectCurveType::Touching).count();
            println!("{name}\t{}\t{touches}", out.curves_3d.len() - touches);
        }
        Ok(())
    }
}

fn next_up(t: f64) -> f64 { t.next_up() }

fn propagate(error: &SolidError) -> bool {
    matches!(error, SolidError::Unported { .. } | SolidError::Cancelled { .. } | SolidError::FaceTrimsUnavailable { .. })
        || error.is_not_certified()
}

fn ignored<T>(result: Result<T>) -> Result<Option<T>> {
    match result {
        Ok(value) => Ok(Some(value)),
        Err(error) if propagate(&error) || matches!(error, SolidError::PreparationRequired { .. }) => Err(error),
        Err(_) => Ok(None),
    }
}

// The fixture uses tensor-product spline surfaces only. Their native rounding bound is emitted verbatim.
fn point_rounding(k: &Kernel, surface: &Surface, uv: Point2) -> Result<Option<f64>> {
    match surface.kind_with_nurb(k)? {
        SurfaceKind::BSpline(spline) => Ok(net_point_rounding(spline, uv)),
        _ => unreachable!(),
    }
}

fn patch(kind: &str, offset: f64, height: f64, reverse: bool) -> Surface {
    if kind == "ring" {
        let square = [1., 0., -1. / 3., 0., 1.];
        let fourth = [1., -1., 1., -1., 1.];
        let rows = (0..=4).map(|i| (0..=4).map(|j| {
            let z = fourth[i] + fourth[j] + 2. * square[i] * square[j] - 0.5 * (square[i] + square[j]) + 0.0625;
            CPoint::new(i as f64 / 2. - 1., j as f64 / 2. - 1., z, 1.)
        }).collect()).collect();
        let knots = vec![0., 0., 0., 0., 0., 1., 1., 1., 1., 1.];
        return Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 4, 4, knots.clone(), knots).unwrap(), false));
    }
    let rows = (0..=2).map(|i| (0..=2).map(|j| {
        let x = if reverse { 1. - i as f64 } else { i as f64 - 1. };
        let y = j as f64 - 1.;
        let z = match kind {
            "saddle" => x * y,
            "shallow-saddle" => 0.05 * x * y,
            "dual-saddle" => ([1., -1., 1.][i] + 0.0625 * x - 0.21875) * y,
            "parabola" => [1., -1., 1.][i],
            "transverse" => 0.5 * x,
            _ => 0.,
        };
        let x = if kind == "collapsed" { x * (y + 1.) / 2. } else { x };
        CPoint::new(offset + x, offset + y, height + z, 1.)
    }).collect()).collect();
    let knots = vec![0., 0., 0., 1., 1., 1.];
    Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 2, 2, knots.clone(), knots).unwrap(), false))
}

fn station(k: &Kernel, tracer: &TangentTracer<'_>, x: [f64; 4]) -> Result<TcPt> {
    let a = tracer.eval(k, 0, x[0], x[1])?.unwrap();
    let b = tracer.eval(k, 1, x[2], x[3])?.unwrap();
    Ok(TcPt { x, p: (a.p + b.p) * 0.5, n: a.n, n2: b.n,
        gap: a.p.distance(b.p), ang: a.n.cross(b.n).length().min(1.).asin() })
}

fn capture_step_and_probe(k: &Kernel, full: Extent2d) -> Result<()> {
    let edge = Extent2d::from_bounds(0.5, 0., 1., 1.);
    let clipped = Extent2d::from_bounds(0., 0., 1., 0.63);
    let clipped_edge = Extent2d::from_bounds(0.5, 0., 1., 0.63);
    let y = Vec3::Y;
    let diagonally_out = unit(Vec3::new(-0.03, 1., 0.));
    for (key, kind, height, tangent, first, second, x, direction, distance) in [
        ("step-tangent", "parabola", 0., true, full, full, [0.5; 4], y, 0.4),
        ("step-clipped", "parabola", 0., true, clipped, full, [0.5, 0.60, 0.5, 0.60], y, 0.3),
        ("step-out", "parabola", 0., true, clipped, full, [0.5, 0.63, 0.5, 0.63], y, 0.3),
        ("step-two-held", "parabola", 0., true, edge, edge, [0.5, 0.40, 0.5, 0.40], diagonally_out, 0.2),
        ("step-held-and-clipped", "parabola", 0., true, clipped_edge, full, [0.5, 0.60, 0.5, 0.60], diagonally_out, 0.3),
        ("step-crossing", "transverse", 0., false, full, full, [0.5; 4], y, 0.25),
        ("step-unresolved", "transverse", 0., false, full, full, [0.5; 4], Vec3::X, 0.25),
        ("step-close-tangent", "plane", 1e-9, true, full, full, [0.5; 4], y, 0.25),
    ] {
        let a = patch("plane", 0., 0., false);
        let b = patch(kind, 0., height, false);
        let mut tracer = TangentTracer::new([&a, &b], [first, second], 1e-6, 3.);
        tracer.tangent = tangent;
        let origin = station(k, &tracer, x)?;
        tracer.sign = if origin.n.dot(origin.n2) < 0. { -1. } else { 1. };
        let (status, next) = tracer.step(k, &origin, direction, distance)?;
        print!("{key}\t{status}");
        if let Some(p) = next {
            for value in [p.p.x, p.p.y, p.p.z, p.x[0], p.x[1], p.x[2], p.x[3], p.gap] {
                print!("\t{value:.17e}");
            }
        }
        println!();
    }
    for (key, kind, offset, height, tangent, x) in [
        ("probe-tangent-line", "parabola", 0., 0., true, [0.5; 4]),
        ("probe-tangent-saddle", "saddle", 0., 0., true, [0.5; 4]),
        ("probe-crossing-saddle", "saddle", 0., 0., false, [0.5; 4]),
        ("probe-parallel-miss", "plane", 0., 1e-9, false, [0.5; 4]),
        ("probe-transverse", "transverse", 0., 0., false, [0.5; 4]),
        ("probe-translated", "transverse", 1e6, 0., false, [0.5; 4]),
        ("probe-coincident-corner", "plane", 0., 0., true, [0.; 4]),
        ("probe-singular", "collapsed", 0., 0., false, [0.5, 0., 0.5, 0.]),
    ] {
        let a = patch("plane", offset, 0., false);
        let b = patch(kind, offset, height, false);
        let mut tracer = TangentTracer::new([&a, &b], [full, full], 1e-6, 3.);
        tracer.tangent = tangent;
        let origin = station(k, &tracer, x)?;
        tracer.sign = if origin.n.dot(origin.n2) < 0. { -1. } else { 1. };
        let mut directions = Vec::new();
        let count = tracer.probe(k, &origin, &mut directions)?;
        print!("{key}\t{count}");
        for d in directions {
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", d.x, d.y, d.z);
        }
        println!();
    }
    Ok(())
}

fn capture_march(k: &Kernel, full: Extent2d) -> Result<()> {
    for (key, kind, tangent, known, seed, direction) in [
        ("march-line", "parabola", true, false, [0.5; 4], Vec3::Y),
        ("march-ring", "ring", true, false, [0.75, 0.5, 0.75, 0.5], Vec3::Y),
        ("march-known-junction", "saddle", false, true, [0.25, 0.5, 0.25, 0.5], Vec3::X),
        ("march-discovered-junction", "saddle", false, false, [0.26, 0.5, 0.26, 0.5], Vec3::X),
    ] {
        let a = patch("plane", 0., 0., false);
        let b = patch(kind, 0., 0., false);
        let mut tracer = TangentTracer::new([&a, &b], [full, full], 1e-6, 3.);
        tracer.tangent = tangent;
        let origin = station(k, &tracer, seed)?;
        tracer.sign = if origin.n.dot(origin.n2) < 0. { -1. } else { 1. };
        let mut nodes = if known { vec![station(k, &tracer, [0.5; 4])?] } else { vec![] };
        let mut points = Vec::new();
        let closed = tracer.march(k, &origin, direction, &origin, &mut points, if tangent { None } else { Some(&mut nodes) })?;
        let last = points.last().unwrap_or(&origin);
        let captured_node = points.iter().any(|p| p.p.length() <= 1e-10);
        print!("{key}\t{}\t{}\t{}\t{}", u8::from(closed), points.len(), u8::from(captured_node), nodes.len());
        for value in [last.p.x, last.p.y, last.p.z, last.x[0], last.x[1], last.x[2], last.x[3], last.gap] {
            print!("\t{value:.17e}");
        }
        println!();
    }
    Ok(())
}

fn capture_fitted_sections(k: &Kernel, full: Extent2d) -> Result<()> {
    let a = Extent2d::from_bounds(0., 0.1, 1., 0.8);
    let b = Extent2d::from_bounds(0., 0.2, 1., 0.9);
    for (key, kind, height, first, second, seed) in [
        ("fitted-tangent-line", "parabola", 0., full, full, Point2::new(0.5, 0.5)),
        ("fitted-clipped-line", "parabola", 0., a, b, Point2::new(0.5, 0.5)),
        ("fitted-tangent-ring", "ring", 0., full, full, Point2::new(0.75, 0.5)),
        ("fitted-saddle", "saddle", 0., full, full, Point2::new(0.5, 0.5)),
        ("fitted-near-miss", "saddle", 1e-9, full, full, Point2::new(0.5, 0.5)),
    ] {
        let plane = patch("plane", 0., 0., false);
        let other = patch(kind, 0., height, false);
        let mut si = SurfaceIntersector::new(k, &plane, &first, &other, &second, false)?;
        si.this_approx_tol_3d = 1e-6;
        let mut out = TsectCurves::default();
        let nodes = find_tangent_curves(k, &mut si, 3., &[[seed, seed]], &mut out)?;
        print!("{key}\t{}\t{}", out.curves_3d.len(), nodes.len());
        for ((space, first_uv), (second_uv, kind)) in out.curves_3d.iter().zip(&out.uv_curves[0])
            .zip(out.uv_curves[1].iter().zip(&out.curve_types)) {
            let interval = space.natural_interval();
            let start = space.evaluate_point(k, interval.min())?;
            let end = space.evaluate_point(k, interval.max())?;
            let tangent = *kind == TsectCurveType::Tangent;
            assert!(tangent || *kind == TsectCurveType::Crossing || *kind == TsectCurveType::NearTangent);
            print!("\t{}\t{}", u8::from(tangent), u8::from(start.distance(end) < 1e-6));
            for i in 0..=8 {
                let t = interval.evaluate(f64::from(i) / 8.);
                let p = space.evaluate_point(k, t)?;
                let uv = first_uv.evaluate_point(k, t)?;
                let st = second_uv.evaluate_point(k, t)?;
                for value in [p.x, p.y, p.z, uv.x, uv.y, st.x, st.y] {
                    print!("\t{value:.17e}");
                }
            }
        }
        println!();
    }
    Ok(())
}

fn capture_reconciliation(k: &Kernel, full: Extent2d) -> Result<()> {
    use solidcore::nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as NurbCurve};

    let seed = Point2::new(0.5, 0.5);
    let plane = patch("plane", 0., 0., false);
    let band_domain = Extent2d::from_bounds(0.497, 0., 1., 1.);
    for (key, kind, tangent, extent) in [
        ("retain-tangent", "parabola", true, 1.),
        ("replace-tangent", "parabola", true, 0.4),
        ("retain-crossing", "saddle", false, 1.),
        ("replace-crossing", "saddle", false, 0.4),
        ("retain-in-tangent-band", "shallow-saddle", false, 1.),
    ] {
        let other = patch(kind, 0., 0., false);
        let band = key == "retain-in-tangent-band";
        let domain = if band { band_domain } else { full };
        let mut si = SurfaceIntersector::new(k, &plane, &domain, &other, &domain, false)?;
        si.this_approx_tol_3d = 1e-6;
        let line = |uv: bool| {
            let points = [if band { 0. } else { -extent }, extent].map(|p| {
                let (x, y) = if tangent { (0., p) } else { (p, 0.) };
                if uv { CPoint::new((x + 1.) / 2., (y + 1.) / 2., NOZ, NOW) } else { CPoint::new(x, y, 0., NOW) }
            });
            let net = NurbCurve::new(points.to_vec(), 1, vec![10., 10., 20., 20.]).unwrap();
            Curve::from(BSplineCurve::from_gw_nurb(if uv { 2 } else { 3 }, &net))
        };
        let mut out = TsectCurves::default();
        out.curves_3d.push(line(false));
        out.uv_curves[0].push(line(true));
        out.uv_curves[1].push(line(true));
        out.curve_types.push(if tangent { TsectCurveType::Tangent } else { TsectCurveType::Crossing });
        out.deviations.push(0.);
        let nodes = find_tangent_curves(k, &mut si, 3., &[[seed, seed]], &mut out)?;
        let retained = out.curves_3d.iter().filter(|curve| curve.natural_interval().min() == 10.).count();
        print!("{key}\t{}\t{}\t{retained}", out.curves_3d.len(), nodes.len());
        write_reconciled_ends(k, &out)?;
    }

    let other = patch("dual-saddle", 0., 0., false);
    let mut si = SurfaceIntersector::new(k, &plane, &full, &other, &full, false)?;
    si.this_approx_tol_3d = 1e-6;
    let mut out = TsectCurves::default();
    let first = Point2::new(0.25, 0.5);
    let nodes = find_tangent_curves(k, &mut si, (8. + 2.4375_f64.powi(2)).sqrt(), &[[first, first]], &mut out)?;
    print!("secondary-saddle\t{}\t{}\t0", out.curves_3d.len(), nodes.len());
    write_reconciled_ends(k, &out)?;
    Ok(())
}

fn write_reconciled_ends(k: &Kernel, out: &TsectCurves) -> Result<()> {
    for (curve, kind) in out.curves_3d.iter().zip(&out.curve_types) {
        let interval = curve.natural_interval();
        let a = curve.evaluate_point(k, interval.min())?;
        let b = curve.evaluate_point(k, interval.max())?;
        print!("\t{}", u8::from(*kind == TsectCurveType::Tangent));
        for value in [a.x, a.y, a.z, b.x, b.y, b.z] { print!("\t{value:.17e}"); }
    }
    println!();
    Ok(())
}

fn capture_partial_coincidence(k: &Kernel, full: Extent2d) -> Result<()> {
    let plane = patch("plane", 0., 0., false);
    // The left span is flat. The right span has height x²(x - 0.5)².
    let height = [0., 0., 1. / 24., -0.125, 0.25];
    let rows = (0usize..=8).map(|i| (0..=2).map(|j| {
        let z = if i <= 4 { 0. } else { height[i - 4] };
        CPoint::new(i as f64 / 4. - 1., j as f64 - 1., z, 1.)
    }).collect()).collect();
    let ku = vec![0., 0., 0., 0., 0., 0.5, 0.5, 0.5, 0.5, 1., 1., 1., 1., 1.];
    let kv = vec![0., 0., 0., 1., 1., 1.];
    let other = Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 4, 2, ku, kv).unwrap(), false));
    let interior = Point2::new(0.25, 0.5);
    let exterior = Point2::new(0.75, 0.5);
    let seeds = [[interior, interior], [exterior, exterior]];
    for (name, count) in [("partial-coincidence-interior", 1), ("partial-coincidence-remote-tangent", 2)] {
        let mut si = SurfaceIntersector::new(k, &plane, &full, &other, &full, false)?;
        si.this_approx_tol_3d = 1e-6;
        let mut out = TsectCurves::default();
        let nodes = find_tangent_curves(k, &mut si, 3., &seeds[..count], &mut out)?;
        print!("{name}\t{}\t{}\t0", out.curves_3d.len(), nodes.len());
        write_reconciled_ends(k, &out)?;
    }
    Ok(())
}

fn double_chart_contact() -> Surface {
    let x = [-1., 0., 1., 0., -1., 0., 1.];
    let z = [0., 0., 0., 2., 1., -1., 1.];
    let rows = (0..7).map(|i| (0..=2).map(|j| CPoint::new(x[i], j as f64 - 1., z[i], 1.)).collect()).collect();
    let ku = vec![0., 0., 0., 0.25, 0.25, 0.75, 0.75, 1., 1., 1.];
    let kv = vec![0., 0., 0., 1., 1., 1.];
    Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 2, 2, ku, kv).unwrap(), false))
}

fn capture_self_domains(k: &Kernel, full: Extent2d) -> Result<()> {
    let surface = double_chart_contact();
    let copy = double_chart_contact();
    let range = |lo, hi| Extent2d::from_bounds(lo, 0., hi, 1.);
    let left = range(0., 0.25);
    let right = range(0.75, 1.);
    for (name, other, a, b) in [
        ("self-same-domain", &surface, full, full),
        ("self-overlapping-domains", &surface, range(0., 0.625), range(0.375, 1.)),
        ("self-touching-domains", &surface, range(0., 0.5), range(0.5, 1.)),
        ("self-disjoint-domains", &surface, left, right),
        ("self-distinct-supports", &copy, full, full),
    ] {
        let guard = SelfDomainGuard { base: SurfaceIntersector::new(k, &surface, &a, other, &b, false)? };
        println!("{name}\t{}", u8::from(guard.trivial_solution_in_both_domains()));
    }

    let mut si = SurfaceIntersector::new(k, &surface, &left, &surface, &right, false)?;
    si.this_approx_tol_3d = 1e-6;
    let mut out = TsectCurves::default();
    let seed = [Point2::new(0.125, 0.5), Point2::new(0.875, 0.5)];
    let nodes = find_tangent_curves(k, &mut si, 3., &[seed], &mut out)?;
    print!("self-disjoint-tangent\t{}\t{}\t0", out.curves_3d.len(), nodes.len());
    write_reconciled_ends(k, &out)?;
    Ok(())
}

fn capture_ribbon_self_intersections() -> Result<()> {
    let all_fixes = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Default::default() };
    let default = Kernel::default();
    for (name, surface, k) in [
        ("self-folded-ribbon", swallowtail_ribbon(), &default),
        ("self-closed-ribbon", figure_eight_ribbon(std::f64::consts::FRAC_PI_2), &all_fixes),
        ("self-crossing-on-seam", figure_eight_ribbon(0.), &all_fixes),
        ("self-varying-rulings", varying_rulings_ribbon(), &all_fixes),
    ] {
        let window = surface.natural_uv_domain_with_nurb(k)?;
        let hit = surface.global_surface_intersect(k, &window, &surface, &window, [false, false], None, None)?;
        print!("{name}\t{}", hit.curves_3d.len());
        for (curve, kind) in hit.curves_3d.iter().zip(&hit.curve_types) {
            let interval = curve.natural_interval();
            let a = curve.evaluate_point(k, interval.min())?;
            let b = curve.evaluate_point(k, interval.max())?;
            print!("\t{}", u8::from(*kind == TsectCurveType::Crossing));
            for coordinate in [a.x, a.y, a.z, b.x, b.y, b.z] {
                print!("\t{coordinate:.17e}");
            }
        }
        println!();
    }
    Ok(())
}

fn varying_rulings_ribbon() -> Surface {
    let xy = [(-1., -1.), (1., 1.), (-1., 1.), (1., -1.)];
    let rows = xy.into_iter().map(|(x, y)| {
        vec![CPoint::new(x, y, 0., 1.), CPoint::new(x, y, 2. + 0.2 * x, 1.)]
    }).collect();
    let ku = vec![0., 0., 1. / 3., 2. / 3., 1., 1.];
    let kv = vec![0., 0., 1., 1.];
    Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 1, 1, ku, kv).unwrap(), false))
}

fn folded_contact(corner_gap: f64, latitude: f64, closed_edge: bool) -> Surface {
    let x = [0., 0.25, 0., -0.25, 0.];
    let h = [0., 0.25, 1. / 3., 0.25, 0.];
    let h2 = [0., 0., 1. / 6., 0., 0.];
    let rows = (0..=4).map(|i| (0..=2).map(|j| {
        let u = i as f64 / 4.;
        let v = j as f64 / 2. - latitude;
        let z = [latitude * latitude, -latitude * (1. - latitude), (1. - latitude).powi(2)][j]
            * if closed_edge { 1. } else { 1. + 0.02 * u };
        CPoint::new(x[i] + corner_gap * u, v, z - 2.5 * h[i] * v + h2[i], 1.)
    }).collect()).collect();
    let ku = vec![0., 0., 0., 0., 0., 1., 1., 1., 1., 1.];
    let kv = vec![0., 0., 0., 1., 1., 1.];
    let net = NurbSurface::new(rows, 4, 2, ku, kv).unwrap();
    Surface::from(BSplineSurface::from_nurb(net, false))
}

fn capture_alternate_corners(k: &Kernel, full: Extent2d) -> Result<()> {
    let window = Extent2d::from_bounds(0., 0., 1., 0.04);
    let center = Point2::new(0.5, 0.5);
    let corner = Point2::new(0., 0.);
    let plane = patch("plane", 0., 0., false);
    for (key, gap, swapped) in [("corner-alias-second", 0., false), ("corner-alias-first", 0., true),
        ("separate-corner", 0.01, false)] {
        let folded = folded_contact(gap, 0., false);
        let (a, da, b, db, seed) = if swapped { (&folded, window, &plane, full, [corner, center]) }
            else { (&plane, full, &folded, window, [center, corner]) };
        let mut si = SurfaceIntersector::new(k, a, &da, b, &db, false)?;
        si.this_approx_tol_3d = 1e-6;
        let mut out = TsectCurves::default();
        let nodes = find_tangent_curves(k, &mut si, 3.3, &[seed], &mut out)?;
        print!("{key}\t{}\t{}", out.curves_3d.len(), nodes.len());
        let charts = if swapped { 0 } else { 1 };
        for (space, parameters) in out.curves_3d.iter().zip(&out.uv_curves[charts]) {
            let range = space.natural_interval();
            let a = space.evaluate_point(k, range.min())?;
            let b = space.evaluate_point(k, range.max())?;
            let (p, q, t) = if a.length() <= b.length() { (a, b, range.min()) } else { (b, a, range.max()) };
            let uv = parameters.evaluate_point(k, t)?;
            for value in [p.x, p.y, p.z, q.x, q.y, q.z, uv.x, uv.y] { print!("\t{value:.17e}"); }
        }
        println!();
    }

    // The pinned pass only enumerates domain corners. Capture each edge-interior UV copy separately.
    let folded = folded_contact(0., 0.25, true);
    let window = Extent2d::from_bounds(0., 0.21, 1., 0.29);
    let mut observations = Vec::new();
    for u in [0., 1.] {
        let mut si = SurfaceIntersector::new(k, &plane, &full, &folded, &window, false)?;
        si.this_approx_tol_3d = 1e-6;
        let mut out = TsectCurves::default();
        let nodes = find_tangent_curves(k, &mut si, 3.3, &[[center, Point2::new(u, 0.25)]], &mut out)?;
        assert_eq!(nodes.len(), 1);
        for (space, parameters) in out.curves_3d.iter().zip(&out.uv_curves[1]) {
            let range = space.natural_interval();
            let a = space.evaluate_point(k, range.min())?;
            let b = space.evaluate_point(k, range.max())?;
            let (p, q, t) = if a.length() <= b.length() { (a, b, range.min()) } else { (b, a, range.max()) };
            let uv = parameters.evaluate_point(k, t)?;
            observations.push([p.x, p.y, p.z, q.x, q.y, q.z, uv.x, uv.y]);
        }
    }
    print!("edge-interior-alias\t{}\t1", observations.len());
    for row in observations { for value in row { print!("\t{value:.17e}"); } }
    println!();
    Ok(())
}

fn main() -> std::result::Result<(), Box<dyn std::error::Error>> {
    let k = Kernel::default();
    let full = Extent2d::from_bounds(0., 0., 1., 1.);
    for (key, kind, translation, height, reverse, seed) in [
        ("saddle", "saddle", 0., 0., false, [0.53, 0.46, 0.49, 0.51]),
        ("opposite-normal", "saddle", 0., 0., true, [0.53, 0.46, 0.49, 0.51]),
        ("translated", "saddle", 1e6, 0., false, [0.53, 0.46, 0.49, 0.51]),
        ("near-miss", "saddle", 0., 1e-9, false, [0.5; 4]),
        ("parallel-miss", "plane", 0., 1e-9, false, [0.5; 4]),
        ("tangent-line", "parabola", 0., 0., false, [0.54, 0.37, 0.49, 0.37]),
        ("transverse", "transverse", 0., 0., false, [0.5; 4]),
    ] {
        let first = patch("plane", translation, 0., false);
        let second = patch(kind, translation, height, reverse);
        let mut tracer = TangentTracer::new([&first, &second], [full, full], 1e-6, 3.);
        let a = tracer.eval(&k, 0, seed[0], seed[1])?.unwrap();
        let b = tracer.eval(&k, 1, seed[2], seed[3])?.unwrap();
        tracer.sign = if a.n.dot(b.n) < 0. { -1. } else { 1. };
        let mut x = seed;
        let candidate = tracer.solve(&k, &mut x, SolveMode::Free, Vec3::ZERO, Vec3::ZERO, None, 0.)?;
        let accepted = candidate.filter(|_| tracer.meets(&k, &x).unwrap() == Some(true));
        print!("{key}\t{}", u8::from(accepted.is_some()));
        if let Some(node) = accepted {
            let si = SurfaceIntersector::new(&k, &first, &full, &second, &full, false)?;
            let uv = [[Point2::new(x[0], x[1]), Point2::new(x[2], x[3])]];
            let (mut xyz, mut first_uv, mut second_uv, mut kinds, mut deviations) = (vec![], vec![], vec![], vec![], vec![]);
            add_tangent_nodes(&k, &si, &uv, &mut xyz, &mut first_uv, &mut second_uv, &mut kinds, &mut deviations)?;
            assert_eq!(kinds, [TsectCurveType::Touching]);
            let p = xyz[0].evaluate_point(&k, xyz[0].natural_interval().min())?;
            assert!(node.p.distance(p) <= 1e-14);
            for value in [p.x, p.y, p.z, x[0], x[1], x[2], x[3], deviations[0]] {
                print!("\t{value:.17e}");
            }
        }
        println!();
    }

    for (key, height) in [("crossing-junction", 0.), ("separated-branches", 1e-9)] {
        let first = patch("plane", 0., 0., false);
        let second = patch("saddle", 0., height, false);
        let mut si = SurfaceIntersector::new(&k, &first, &full, &second, &full, false)?;
        si.this_approx_tol_3d = 1e-6;
        let mut out = TsectCurves::default();
        let mid = Point2::new(0.5, 0.5);
        let nodes = find_tangent_curves(&k, &mut si, 2., &[[mid, mid]], &mut out)?;
        println!("{key}\t{}", nodes.len());
    }
    capture_step_and_probe(&k, full)?;
    capture_march(&k, full)?;
    capture_fitted_sections(&k, full)?;
    capture_reconciliation(&k, full)?;
    capture_partial_coincidence(&k, full)?;
    capture_self_domains(&k, full)?;
    capture_ribbon_self_intersections()?;
    capture_retraced_ribbons(&k)?;
    capture_boundary_starts(&k, full)?;
    capture_boundary_clusters(&k, full)?;
    boundary_end_clusters::capture(&k, full)?;
    boundary_reconciliation::capture(&k, full)?;
    capture_alternate_corners(&k, full)?;
    Ok(())
}

fn capture_boundary_starts(k: &Kernel, full: Extent2d) -> Result<()> {
    let floor = boundary_patch(|u, v| Point3::new(u, v, 0.));
    let wall = boundary_patch(|u, v| Point3::new(0.4, 3. * u - 1., 2. * v - 1.));
    let diagonal = boundary_patch(|u, v| Point3::new(u, u, 2. * v - 1.));
    let touch = boundary_patch(|u, v| Point3::new(1. + u, -u, 2. * v - 1.));
    let edge = boundary_patch(|u, v| Point3::new(0., u, 2. * v - 1.));
    let tangent_exit = parabolic_boundary_patch(1.);
    let tangent_entry = parabolic_boundary_patch(-1.);
    let short_edge = boundary_patch(|u, v| Point3::new(0., 0.4 + 0.005 * u, 2. * v - 1.));
    let folded = folded_boundary_patch();
    let cutting_wall = boundary_patch(|u, v| Point3::new(0.25, 3. * u - 1., 2. * v - 1.));
    let field = Extent3d::from_bounds(-10., -10., -10., 10., 10., 10.);
    for (name, first, other, a, b) in [
        ("boundary-entry-exit", &floor, &wall, true, true),
        ("boundary-entry-owner-disabled", &floor, &wall, false, true),
        ("boundary-two-shared-corners", &floor, &diagonal, true, true),
        ("boundary-isolated-corner", &floor, &touch, true, true),
        ("boundary-shared-edge", &floor, &edge, true, true),
        ("boundary-tangent-edge-exit", &floor, &tangent_exit, true, true),
        ("boundary-tangent-edge-entry", &floor, &tangent_entry, true, true),
        ("boundary-short-edge", &floor, &short_edge, true, false),
        ("boundary-folded-starts", &folded, &cutting_wall, true, true),
    ] {
        let mut si = SurfaceIntersector::new(k, first, &full, other, &full, false)?;
        si.this_approx_tol_3d = 1e-6;
        si.set_use_surface_edges(a, b);
        let mut out = TsectCurves::default();
        si.find_boundary_start_points(k, &field, &mut out)?;
        let contacts = out.curve_types.iter().filter(|ty| **ty == TsectCurveType::Touching).count();
        print!("{name}\t{}\t{contacts}\t{}", si.start_points().len(), out.curves_3d.len() - contacts);
        for &id in si.start_points() {
            let point = si.point(id)?;
            let p = point.crv_pos();
            let uv = point.uv_pos(SrfIndex::First);
            let st = point.uv_pos(SrfIndex::Second);
            for x in [p.x, p.y, p.z, uv.x, uv.y, st.x, st.y] { print!("\t{x:.17e}"); }
        }
        for i in 0..out.curves_3d.len() {
            let span = out.curves_3d[i].natural_interval();
            let fractions: &[f64] = if out.curve_types[i] == TsectCurveType::Touching { &[0.] } else { &[0., 0.5, 1.] };
            for &fraction in fractions {
                let t = span.evaluate(fraction);
                let p = out.curves_3d[i].evaluate_point(k, t)?;
                let uv = out.uv_curves[0][i].evaluate_point(k, t)?;
                let st = out.uv_curves[1][i].evaluate_point(k, t)?;
                for x in [p.x, p.y, p.z, uv.x, uv.y, st.x, st.y] { print!("\t{x:.17e}"); }
            }
        }
        println!();
    }
    Ok(())
}

fn folded_boundary_patch() -> Surface {
    let rows = [1., -1., 1.].into_iter().zip([-0.2, 0., 0.2]).map(|(x, z)|
        vec![CPoint::new(x, 0., 0., 1.), CPoint::new(x, 1., z, 1.)]).collect();
    Surface::from(BSplineSurface::from_nurb(
        NurbSurface::new(rows, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]).unwrap(), false))
}

fn capture_boundary_clusters(k: &Kernel, full: Extent2d) -> Result<()> {
    use solidcore::intersect::surface_intersector::{IntersectionPointType as Kind, TsectPnt};

    let a = boundary_patch(|u, v| Point3::new(u, v, 0.));
    let b = boundary_patch(|u, v| Point3::new(u, v, 0.));
    let narrow = boundary_patch(|u, v| Point3::new(0.2 + 0.005 * u, v, 0.));
    let rows = [0., 0.5, 1.].into_iter().zip([0., 12e-6, 0.]).map(|(u, h)|
        [0., 1.].map(|v| CPoint::new(0.2 + 0.005 * u, v, h, 1.)).to_vec()).collect();
    let gap = Surface::from(BSplineSurface::from_nurb(
        NurbSurface::new(rows, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]).unwrap(), false));
    for (name, first, second, u0, u1, v1, kind0, kind1, d0, d1) in [
        ("boundary-cluster-prefers-tangent", &a, &b, 0.25, 0.254, 0., Kind::Coincidence, Kind::TangentCurve, 0., 8e-7),
        ("boundary-cluster-prefers-smaller-gap", &a, &b, 0.25, 0.254, 0., Kind::TangentCurve, Kind::TangentCurve, 8e-7, 2e-7),
        ("boundary-cluster-keeps-earlier", &a, &b, 0.25, 0.254, 0., Kind::TangentCurve, Kind::TangentCurve, 2e-7, 8e-7),
        ("boundary-cluster-skips-other-side", &a, &b, 0.25, 0.254, 0.02, Kind::TangentCurve, Kind::TangentCurve, 8e-7, 2e-7),
        ("boundary-cluster-keeps-crossing", &a, &b, 0.25, 0.254, 0., Kind::Crossing, Kind::TangentCurve, 8e-7, 2e-7),
        ("boundary-cluster-skips-distant", &a, &b, 0.25, 0.35, 0., Kind::TangentCurve, Kind::TangentCurve, 8e-7, 2e-7),
        ("boundary-cluster-checks-between", &narrow, &gap, 0., 1., 0., Kind::TangentCurve, Kind::TangentCurve, 8e-7, 2e-7),
    ] {
        let mut si = SurfaceIntersector::new(k, first, &full, second, &full, false)?;
        si.this_approx_tol_3d = 1e-6;
        for (u, v, kind, deviation) in [(u0, 0., kind0, d0), (u1, v1, kind1, d1)] {
            let uv = [Point2::new(u, 0.), Point2::new(u, v)];
            let mut point = TsectPnt::new();
            point.classify_point_params(uv, [Some(first), Some(second)], &[full, full], 1e-12);
            *point.uv_pos_mut(SrfIndex::First) = uv[0];
            *point.uv_pos_mut(SrfIndex::Second) = uv[1];
            *point.srf_pos_mut(SrfIndex::First) = first.evaluate_point(k, uv[0])?;
            *point.srf_pos_mut(SrfIndex::Second) = second.evaluate_point(k, uv[1])?;
            *point.crv_deriv_mut() = Vec3::X;
            point.point_type = kind;
            point.deviation = deviation;
            let id = si.alloc_point(point);
            si.add_start_point(k, id)?;
        }
        print!("{name}\t{}", si.start_points().len());
        let mut kept = Vec::new();
        for &id in si.start_points() { kept.push(si.point(id)?.uv_pos(SrfIndex::First).x); }
        kept.sort_by(f64::total_cmp);
        for u in kept { print!("\t{u:.17e}"); }
        println!();
    }
    Ok(())
}

mod boundary_end_clusters {
    use super::*;
    use solidcore::intersect::surface_intersector::{IntersectionPointType as Kind, TsectId, TsectPnt};

    struct EndClusterPass<'s> {
        base: SurfaceIntersector<'s>,
        start_points: Vec<TsectId>,
        curve_points: Vec<TsectId>,
    }

    impl<'s> std::ops::Deref for EndClusterPass<'s> {
        type Target = SurfaceIntersector<'s>;
        fn deref(&self) -> &Self::Target { &self.base }
    }

    include!(concat!(env!("OUT_DIR"), "/boundary_end_clusters.rs"));

    pub(super) fn capture(k: &Kernel, full: Extent2d) -> Result<()> {
        let a = boundary_patch(|u, v| Point3::new(u, v, 0.));
        let b = boundary_patch(|u, v| Point3::new(u, v, 0.));
        let narrow = boundary_patch(|u, v| Point3::new(0.2 + 0.005 * u, v, 0.));
        let rows = [0., 0.5, 1.].into_iter().zip([0., 12e-6, 0.]).map(|(u, h)|
            [0., 1.].map(|v| CPoint::new(0.2 + 0.005 * u, v, h, 1.)).to_vec()).collect();
        let gap = Surface::from(BSplineSurface::from_nurb(
            NurbSurface::new(rows, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]).unwrap(), false));
        for (name, first, second, end_count, separated) in [
            ("end-cluster-both-ends", &a, &b, 2, false),
            ("end-cluster-untraced", &a, &b, 0, false),
            ("end-cluster-one-witness", &a, &b, 1, false),
            ("end-cluster-separated", &narrow, &gap, 2, true),
        ] {
            let mut base = SurfaceIntersector::new(k, first, &full, second, &full, false)?;
            base.this_approx_tol_3d = 1e-6;
            let mut point = |u, v, other_v, kind| -> Result<TsectId> {
                let uv = [Point2::new(u, v), Point2::new(u, other_v)];
                let mut p = TsectPnt::new();
                p.classify_point_params(uv, [Some(first), Some(second)], &[full, full], 1e-12);
                *p.uv_pos_mut(SrfIndex::First) = uv[0];
                *p.uv_pos_mut(SrfIndex::Second) = uv[1];
                *p.srf_pos_mut(SrfIndex::First) = first.evaluate_point(k, uv[0])?;
                *p.srf_pos_mut(SrfIndex::Second) = second.evaluate_point(k, uv[1])?;
                p.point_type = kind;
                Ok(base.alloc_point(p))
            };
            let ends = if separated { [(0., 0.), (0., 1.)] } else { [(0.3, 0.), (0.7, 1.)] };
            let mut curve_points = Vec::new();
            for (u, v) in ends.into_iter().take(end_count) {
                curve_points.push(point(u, v, v, Kind::Crossing)?);
            }
            let candidates = if separated {
                vec![(1., 0., 0., Kind::TangentCurve)]
            } else {
                vec![(0.304, 0., 0., Kind::TangentCurve), (0.696, 1., 1., Kind::Coincidence),
                    (0.303, 0., 0., Kind::Crossing), (0.45, 0., 0., Kind::TangentCurve),
                    (0.302, 0., 0.02, Kind::TangentCurve), (0.7, 1., 1., Kind::TangentCurve)]
            };
            let start_points = candidates.into_iter().map(|(u, v, other_v, kind)| point(u, v, other_v, kind)).collect::<Result<Vec<_>>>()?;
            let mut pass = EndClusterPass { base, start_points, curve_points };
            pass.remove_end_tangent_clusters(k)?;
            print!("{name}\t{}", pass.start_points.len());
            for &id in &pass.start_points { print!("\t{:.17e}", pass.point(id)?.uv_pos(SrfIndex::First).x); }
            println!();
        }
        Ok(())
    }
}

fn boundary_patch(f: impl Fn(f64, f64) -> Point3) -> Surface {
    let rows = [0., 1.].map(|u| [0., 1.].map(|v| {
        let p = f(u, v);
        CPoint::new(p.x, p.y, p.z, 1.)
    }).to_vec()).to_vec();
    let knots = vec![0., 0., 1., 1.];
    Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 1, 1, knots.clone(), knots).unwrap(), false))
}

fn parabolic_boundary_patch(sign: f64) -> Surface {
    let rows = [0., 0.5, 1.].into_iter().zip([0.25, -0.25, 0.25]).map(|(u, h)|
        [0., 1.].map(|v| CPoint::new(u, v, v + sign * h, 1.)).to_vec()).collect();
    Surface::from(BSplineSurface::from_nurb(
        NurbSurface::new(rows, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]).unwrap(), false))
}

fn capture_retraced_ribbons(k: &Kernel) -> Result<()> {
    let linear = retraced_ribbon(false, false);
    let projective = retraced_ribbon(true, false);
    let sheared = retraced_ribbon(false, true);
    for (name, surface, a, b) in [
        ("self-retrace-line", &linear, [0., 0., 0.25, 1.], [0.75, 0., 1., 1.]),
        ("self-retrace-projective", &projective, [0.8125, 0., 1., 0.8125], [0.0625, 0.375, 0.25, 1.]),
        ("self-retrace-axial-contact", &linear, [0., 0., 0.25, 0.375], [0.75, 0., 1., 0.5]),
        ("self-retrace-axial-gap", &linear, [0., 0., 0.25, 0.25], [0.75, 0., 1., 0.5]),
        ("self-retrace-sheared", &sheared, [0., 0., 0.25, 1.], [0.75, 0., 1., 1.]),
        ("self-retrace-sheared-reversed", &sheared, [0.75, 0.125, 0.96875, 0.75], [0.03125, 0.125, 0.25, 0.875]),
    ] {
        let rect = |[u0, v0, u1, v1]: [f64; 4]| Extent2d::from_bounds(u0, v0, u1, v1);
        // Separate surface identities ask the native bounded coincidence solver
        // for the region shared by the two visits of the original ribbon.
        let other = surface.clone();
        let hit = solidcore_ssi::global_surface_intersect(k, surface, &rect(a), &other, &rect(b), Some(1e-6), Some(0.02))
            .unwrap_or_else(|error| panic!("{name}: {error}")).curves;
        print!("{name}\t{}", hit.curves_3d.len());
        for (i, curve) in hit.curves_3d.iter().enumerate() {
            print!("\t{}", hit.curve_types[i] as u32);
            let uv = hit.surface1_uv_curves[i].as_ref().unwrap();
            let st = hit.surface2_uv_curves[i].as_ref().unwrap();
            let span = curve.natural_interval();
            for f in [0., 0.5, 1.] {
                let t = span.evaluate(f);
                let p = curve.evaluate_point(k, t)?;
                let a = uv.evaluate_point(k, t)?;
                let b = st.evaluate_point(k, t)?;
                for value in [p.x, p.y, p.z, a.x, a.y, b.x, b.y] { print!("\t{value:.17e}"); }
            }
        }
        println!();
    }
    Ok(())
}

fn retraced_ribbon(projective: bool, varying_offset: bool) -> Surface {
    let x = if projective { [0., 2., 2., 3., 2., 0.] } else { [0., 2., 2., 0., 0., 2.] };
    let y = [0., 0., 1., 1., 0., 0.];
    let rows = (0..6).map(|i| {
        let base = if i < 2 { 0. } else if varying_offset { if i == 5 { 2.5 } else { 0.5 } } else { 0.75 };
        let w = if projective && i == 5 { 2. } else { 1. };
        [base, base + 2.].map(|z| CPoint::new(w * x[i], w * y[i], w * z, w)).to_vec()
    }).collect();
    let ku = vec![0., 0., 0.25, 0.375, 0.5, 0.75, 1., 1.];
    let kv = vec![0., 0., 1., 1.];
    Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 1, 1, ku, kv).unwrap(), false))
}
