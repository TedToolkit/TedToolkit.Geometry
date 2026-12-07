use std::{error::Error, f64::consts::TAU};

use solidcore::{Kernel, Vec3};
use solidcore::math::Point2;
use solidcore::nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::p1::SurfParamType, crv_basic, math::CPoint};
use solidcore::nurbs::{b_spline_surface::BSplineSurface, srf_basic::Direction, srf_common::{corner_pts, extrude_crv}};
use solidcore::surface::surface::Surface;
use solidcore::sweep::api_surfaces::{create_ruled_surface, create_skin};
use solidcore_ops::sweep::{Curve, planar_faces};

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let near = spline(2, &[[0., 0., 0.], [1., 2., 0.], [3., -1., 0.], [5., 0., 0.]],
        &[0., 0., 0., 0.4, 1., 1., 1.], &[])?;
    let shifted = spline(2, &[[2., 0., 5.], [2., 1., 5.], [5., 2., 5.], [6., 0., 5.]],
        &[0., 0., 0., 0.4004, 1., 1., 1.], &[])?;
    let rational = spline(2, &[[0., 0., 0.], [2., 3., 1.], [5., 0., 0.]], &[2., 2., 2., 6., 6., 6.], &[1., 0.7, 1.])?;
    let straight = spline(1, &[[1., -1., 4.], [7., 2., 4.]], &[5., 5., 14., 14.], &[])?;
    emit_surface(&k, "standalone-ruled-near", create_ruled_surface(&near, &shifted)?)?;
    emit_surface(&k, "standalone-ruled-rational", create_ruled_surface(&rational, &straight)?)?;
    emit_surface(&k, "standalone-ruled-u", solidcore::nurbs::b_spline_surface::BSplineSurface::create_ruled_surface(
        &rational, &straight, SurfParamType::U)?)?;
    let corners = [Vec3::ZERO, Vec3::new(10., 0., 0.), Vec3::new(0., 12., 0.), Vec3::new(10., 12., 3.)];
    emit_surface(&k, "standalone-bilinear", BSplineSurface::from_nurb(
        corner_pts(corners[0], corners[1], corners[2], corners[3])?, false))?;
    let mut profile = homogeneous_spline(2, &[[0., 0., 0.], [2., 3., 1.], [5., 0., 0.]],
        &[2., 2., 2., 6., 6., 6.], &[1., 0.7, 1.])?;
    let direction = Vec3::new(2., -3., 6.);
    for (name, axis, distance) in [("extrusion-v", Direction::V, 14.), ("extrusion-u", Direction::U, -14.)] {
        emit_surface(&k, &format!("standalone-{name}"), BSplineSurface::from_nurb(
            extrude_crv(&mut profile, direction, distance, axis)?, false))?;
    }
    print_row("standalone-extrusion-refusals", [extrude_crv(&mut profile, Vec3::ZERO, 1., Direction::U).is_err(),
        extrude_crv(&mut profile, direction, 1., Direction::UV).is_err()].map(|flag| u8::from(flag) as f64));

    let upper = spline(2, &[[2., 0., 11.], [4., 1., 11.], [8., 2., 11.]], &[4., 4., 4., 9., 9., 9.], &[1., 1.1, 1.])?;
    let end = spline(2, &[[3., -1., 17.], [5., 2., 17.], [8., -2., 17.]], &[0., 0., 0., 1., 1., 1.], &[1., 0.9, 1.])?;
    emit_surface(&k, "standalone-skin-two", create_skin(&k, &[near, shifted])?)?;
    emit_surface(&k, "standalone-skin-rational", create_skin(&k, &[rational.clone(), straight, upper, end])?)?;
    print_row("standalone-skin-refusals", [create_skin(&k, &[]).is_err(), create_skin(&k, &[rational]).is_err()]
        .map(|v| u8::from(v) as f64));

    let tilt = |[x, y, _]: [f64; 3]| [x + 5., y * 0.8 - 2., y * 0.6 + 10.];
    let plane = [[0., 0., 0.], [8., 0., 0.], [8., 4., 0.], [0., 4., 0.]].map(tilt);
    let shuffled = vec![line(plane[2], plane[3]), line(plane[1], plane[0]), line(plane[3], plane[0]), line(plane[1], plane[2])];
    emit_sheet("standalone-planar-tilted", &shuffled)?;
    let annulus = [ring([4., 2., 1.], 2., true), ring([4., 2., 1.], 5., false)];
    emit_sheet("standalone-planar-annulus", &annulus)?;
    let mut nested = rect(3., 3., 4., 4.);
    nested.extend(rect(15., 0., 18., 2.));
    nested.extend(rect(0., 0., 10., 10.));
    nested.extend(rect(2., 2., 8., 8.));
    emit_sheet("standalone-planar-islands", &nested)?;

    let bow = polygon(&[[0., 0., 0.], [4., 4., 0.], [0., 4., 0.], [4., 0., 0.]]);
    let warped = polygon(&[[0., 0., 0.], [4., 0., 0.], [4., 4., 1.], [0., 4., 0.]]);
    print_row("standalone-planar-refusals", [
        planar_faces(&[]).is_err(), planar_faces(&shuffled[..3]).is_err(), planar_faces(&bow).is_err(), planar_faces(&warped).is_err(),
    ].map(|v| u8::from(v) as f64));
    Ok(())
}

pub(super) fn spline(degree: usize, coordinates: &[[f64; 3]], knots: &[f64], weights: &[f64]) -> Result<BSplineCurve, Box<dyn Error>> {
    Ok(BSplineCurve::from_nurb(homogeneous_spline(degree, coordinates, knots, weights)?, 3, false))
}

fn homogeneous_spline(degree: usize, coordinates: &[[f64; 3]], knots: &[f64], weights: &[f64])
    -> Result<crv_basic::Curve, Box<dyn Error>> {
    let points = coordinates.iter().enumerate().map(|(i, &p)| {
        let point = Vec3::from_array(p);
        if weights.is_empty() { CPoint::from_point(point) } else { CPoint::weighted(point, weights[i]) }
    }).collect();
    Ok(crv_basic::Curve::new(points, degree, knots.to_vec())?)
}

pub(super) fn emit_surface(k: &Kernel, key: &str, surface: solidcore::nurbs::b_spline_surface::BSplineSurface) -> Result<(), Box<dyn Error>> {
    let surface = Surface::from(surface);
    let bounds = surface.natural_uv_domain_if_built();
    let a = bounds.min();
    let b = bounds.max();
    let mut values = vec![a.x, a.y, b.x, b.y];
    for u in [0., 0.137, 0.4002, 0.723, 1.] {
        for v in [0., 0.193, 0.4002, 0.834, 1.] {
            let p = surface.evaluate_point(k, Point2::new(a.x + (b.x - a.x) * u, a.y + (b.y - a.y) * v))?;
            values.extend([p.x, p.y, p.z]);
        }
    }
    print_row(key, values);
    Ok(())
}

fn emit_sheet(key: &str, curves: &[Curve]) -> Result<(), Box<dyn Error>> {
    let body = planar_faces(curves).map_err(|e| format!("{key}: {e:?}"))?;
    let (record, order) = body.to_record()?;
    let mut row = vec![record.faces.len() as f64, record.edges.len() as f64, record.vertices.len() as f64];
    let mut faces = Vec::new();
    for (index, face) in record.faces.iter().enumerate() {
        faces.push((body.face_area(&order, index, 1e-8)?, face.loops.len()));
    }
    faces.sort_by(|p, q| p.0.total_cmp(&q.0));
    for (area, loops) in faces { row.extend([area, loops as f64]); }
    print_row(key, row);
    Ok(())
}

fn line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }

fn polygon(points: &[[f64; 3]]) -> Vec<Curve> {
    points.iter().copied().enumerate().map(|(i, p)| line(p, points[(i + 1) % points.len()])).collect()
}

fn rect(x: f64, y: f64, x1: f64, y1: f64) -> Vec<Curve> {
    polygon(&[[x, y, 0.], [x1, y, 0.], [x1, y1, 0.], [x, y1, 0.]])
}

fn ring(center: [f64; 3], radius: f64, reverse: bool) -> Curve {
    Curve::Arc { center, axis: [0., 0., if reverse { -1. } else { 1. }], reference: [1., 0., 0.], radius, start: 0., end: TAU }
}
