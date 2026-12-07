// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Kernel, Result, Vec3};
use solidcore::blend::{identify_fillet::{calculate_fillet_radius, test_for_fillet_cross_section, test_for_fillet_surface_u_or_v},
    round_room::{boundary_crossings, rounds_cross}};
use solidcore::curve::curve::Curve;
use solidcore::nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::{BSplineSurface, SurfParamType},
    crv_basic::Curve as Nurb, math::{CPoint, NOW}};
use solidcore::primitive::{api_curves::create_line_segment, api_primitives::{create_box, create_cylinder}};
use solidcore::surface::surface::{Surface, SurfaceKind};
use solidcore::topology::edge;

fn main() -> Result<()> {
    let mut k = Kernel::default();
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let a = 0.5522847498307936;
    for (name, degree, controls, tol) in [
        ("point", 1, vec![p(2., 3., 0.); 2], 1e-6),
        ("line", 1, vec![p(0., 0., 0.), p(3., 4., 0.)], 1e-6),
        ("circular", 2, vec![q(3., 0., 0., 1.), q(3., 3., 0., w), q(0., 3., 0., 1.)], 1e-6),
        ("approximate", 3, vec![p(1., 0., 0.), p(1., a, 0.), p(a, 1., 0.), p(0., 1., 0.)], 0.0006),
        ("cubic", 3, vec![p(0., 0., 0.), p(1., 2., 0.), p(3., -1., 1.), p(4., 1., 0.)], 1e-6),
        ("quintic", 5, vec![p(0., 0., 0.), p(1., 2., 0.), p(2., 7., 1.), p(3., -4., 0.), p(4., -1., 1.), p(5., 1., 0.)], 1e-6),
        ("septic", 7, vec![p(0., 0., 0.), p(1., 2., 0.), p(2., 7., 1.), p(3., -4., 0.), p(4., 4., 1.), p(5., -3., 2.), p(6., -1., 1.), p(7., 1., 0.)], 1e-6),
    ] {
        let mut knots = vec![0.; degree + 1];
        knots.extend(vec![1.; degree + 1]);
        let curve = as_curve(degree, controls, knots)?;
        observe_rib(&k, name, &curve, tol)?;
    }
    let uneven = as_curve(1, vec![p(0., 0., 0.), p(1., 4., 1.), p(2., -4., 3.), p(5., 0., 0.)],
        vec![0., 0., 0.3, 0.7, 1., 1.])?;
    observe_rib(&k, "piecewise", &uneven, 1e-6)?;

    let circle = |r, z| vec![q(r, 0., z, 1.), q(r, r, z, w), q(0., r, z, 1.)];
    let planar = [vec![p(0., 0., 0.), p(0., 3., 0.)], vec![p(2., 0., 0.), p(2., 3., 0.)]];
    for (name, net, u, v) in [
        ("radius", vec![circle(2., 0.), circle(2., 5.)], vec![0., 0., 1., 1.], vec![0., 0., 0., 1., 1., 1.]),
        ("variable", vec![circle(1., 0.), circle(2., 5.)], vec![0., 0., 1., 1.], vec![0., 0., 0., 1., 1., 1.]),
        ("flat", planar.to_vec(), vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]),
        ("interior-mismatch", vec![circle(2., 0.), vec![q(2., 0., 2., 1.), q(3., 3., 2., w), q(0., 2., 2., 1.)], circle(2., 5.)],
            vec![0., 0., 0.5, 1., 1.], vec![0., 0., 0., 1., 1., 1.]),
    ] {
        let surface = Surface::from(BSplineSurface::from_data(net.len() - 1, net[0].len() - 1, 1, v.len() / 2 - 1,
            u.len() - 1, v.len() - 1, &net, &u, &v)?);
        observe_surface(&k, name, &surface, SurfParamType::U)?;
        if name == "radius" {
            observe_surface(&k, "crossed-axis", &surface, SurfParamType::V)?;
        }
    }

    let mut cube = create_box(&mut k, Vec3::ZERO, 30., 20., 10.)?;
    let front = cube.edge_list().iter().copied().find(|&id| {
        let e = cube.edge(id).unwrap();
        e.curve.as_ref().unwrap().evaluate_point(&k, e.interval.evaluate(0.5)).unwrap().distance(Vec3::new(15., 0., 10.)) < 1e-9
    }).unwrap();
    let top = edge::faces(&cube, front, None)?.into_iter().find(|&f|
        matches!(cube.face(f).unwrap().surface.as_ref().unwrap().kind(), SurfaceKind::Plane(p) if p.is_planar().1.z.abs() > 0.5)).unwrap();
    let neighbor = edge::faces(&cube, front, None)?.into_iter().find(|&f| f != top).unwrap();
    emit("regular-boundary", [boundary_crossings(&k, &cube, top)?.len() as f64]);
    emit("round-valid", [f64::from(rounds_cross(&k, &cube, &[top]).is_ok())]);
    let start = edge::start_end_vertices(&cube, front)?.0.unwrap();
    let a = Vec3::new(0., 0., 10.);
    let b = Vec3::new(30., 25., 10.);
    let line = Curve::from(if cube.vertex(start)?.point.x < 15. { create_line_segment(a, b)? } else { create_line_segment(b, a)? });
    let model = cube.edge_mut(front)?;
    model.interval = line.natural_interval();
    model.curve = Some(line);
    let points = boundary_crossings(&k, &cube, top)?;
    emit("crossed-boundary", [points.len() as f64].into_iter().chain(points.into_iter().flat_map(|p| [p.x, p.y, p.z])));
    let refused = matches!(rounds_cross(&k, &cube, &[neighbor, neighbor]), Err(solidcore::SolidError::RoundRefused { .. }));
    emit("round-refused", [f64::from(refused)]);
    let (a, b) = if cube.vertex(start)?.point.x < 15. { (0., 30.) } else { (30., 0.) };
    let folded = as_curve(2, vec![p(a, 0., 10.), p(15., 50., 10.), p(b, 0., 10.)], vec![0., 0., 0., 1., 1., 1.])?;
    let model = cube.edge_mut(front)?;
    model.interval = folded.natural_interval();
    model.curve = Some(folded);
    let mut points = boundary_crossings(&k, &cube, top)?;
    points.sort_by(|a, b| a.x.total_cmp(&b.x));
    emit("folded-boundary", [points.len() as f64].into_iter().chain(points.into_iter().flat_map(|p| [p.x, p.y, p.z])));
    let cylinder = create_cylinder(&mut k, Vec3::ZERO, 2., 4.)?;
    let wall = cylinder.face_list().iter().copied().find(|&f| !matches!(
        cylinder.face(f).unwrap().surface.as_ref().unwrap().kind(), SurfaceKind::Plane(_))).unwrap();
    emit("curved-boundary", [boundary_crossings(&k, &cylinder, wall)?.len() as f64]);
    Ok(())
}

fn observe_rib(k: &Kernel, name: &str, curve: &Curve, tol: f64) -> Result<()> {
    let value = test_for_fillet_cross_section(k, curve, tol)?;
    emit(name, [value.cross_section.map(f64::from).unwrap_or(-1.), value.distance.unwrap_or(-1.), value.radius]);
    Ok(())
}

fn observe_surface(k: &Kernel, name: &str, surface: &Surface, axis: SurfParamType) -> Result<()> {
    let value = test_for_fillet_surface_u_or_v(k, surface, axis, 1e-6, name != "crossed-axis")?;
    let range = value.min_max_radii.filter(|bounds| bounds.min() <= bounds.max());
    emit(name, [f64::from(value.is_fillet_surface), f64::from(value.cross_section), f64::from(value.solver_type),
        f64::from(value.normal_is_outward), value.radius, value.dist, range.map_or(-1., |bounds| bounds.min()),
        range.map_or(-1., |bounds| bounds.max())]);
    if ["radius", "variable", "flat"].contains(&name) {
        let (radius, center) = calculate_fillet_radius(k, surface, axis, 0.5, true, Some(1e-6))?;
        emit(&format!("{name}-station"), [radius, f64::from(center.unwrap_or(false))]);
    }
    Ok(())
}

fn as_curve(degree: usize, controls: Vec<CPoint>, knots: Vec<f64>) -> Result<Curve> {
    Ok(Curve::from(BSplineCurve::from_nurb(Nurb::new(controls, degree, knots)?, 3, false)))
}

fn p(x: f64, y: f64, z: f64) -> CPoint { CPoint::new(x, y, z, NOW) }

fn q(x: f64, y: f64, z: f64, w: f64) -> CPoint { CPoint::new(x * w, y * w, z * w, w) }

fn emit(name: &str, values: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in values { print!("\t{value:.17}"); }
    println!();
}
