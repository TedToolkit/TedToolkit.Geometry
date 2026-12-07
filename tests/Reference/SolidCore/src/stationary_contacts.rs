// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the stationary contact regressions in solidcore/tests/issue_394_ssi_tangent_contact_points.rs.

use solidcore::{
    Kernel,
    geom::extent2d::Extent2d,
    math::{Vec2, Vec3},
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic::{Direction, Surface as Nurbs}, srf_tool::p1::insert_knot},
    surface::{plane::Plane, surface::{Surface, p2::{SurfaceKind, TsectCurveType}}},
};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let plane = plane(3.0);
    for (key, shift) in [("apex", 0.0), ("near-miss", 5e-7)] {
        let graph = polynomial(2, 2, |i, j| {
            let a = [-2., 0., 2.];
            let z = [4., -4., 4.];
            [a[i], a[j], z[i] + z[j] + shift]
        })?;
        observe(&k, key, &graph, &plane)?;
    }

    let a = 2.5e-5;
    let graph = nearby_contacts(a, 0.001, 0.01)?;
    observe(&k, "close", &graph, &plane)?;
    observe(&k, "swapped", &plane, &graph)?;
    let SurfaceKind::BSpline(spline) = graph.kind() else { unreachable!() };
    let net = insert_knot(spline.gw_nurb().ok_or("Missing spline")?, 0.25, 4, Direction::U)?;
    let with_knot = Surface::from(BSplineSurface::from_nurb(net, false));
    observe(&k, "distant-knot", &with_knot, &plane)?;
    observe(&k, "clipped", &graph, &self::plane(a + 4e-15))?;

    let cap = polynomial(1, 2, |i, j| {
        let reach = j as f64 / 2.;
        [if i == 0 { reach } else { 0. }, if i == 1 { reach } else { 0. }, if j == 2 { 1. } else { 0. }]
    })?;
    observe(&k, "pole", &cap, &plane)?;
    observe(&k, "pole-swapped", &plane, &cap)?;
    observe(&k, "pole-near-miss", &cap, &plane_at(3., -5e-7))?;

    let mixed = crossing_and_contact(5e-5, 0.001, 0.001)?;
    observe_with_crossing(&k, "mixed", &mixed, &plane, true)?;
    Ok(())
}

fn polynomial(degree_u: usize, degree_v: usize, control: impl Fn(usize, usize) -> [f64; 3]) -> Result<Surface, Box<dyn Error>> {
    let knots = |degree| [vec![0.; degree + 1], vec![1.; degree + 1]].concat();
    let net = (0..=degree_u).map(|i| (0..=degree_v).map(|j| {
        let [x, y, z] = control(i, j);
        CPoint::new(x, y, z, 1.)
    }).collect()).collect();
    let spline = Nurbs::new(net, degree_u, degree_v, knots(degree_u), knots(degree_v))?;
    Ok(Surface::from(BSplineSurface::from_nurb(spline, false)))
}

fn nearby_contacts(a: f64, l: f64, b: f64) -> Result<Surface, Box<dyn Error>> {
    let a2 = a * a;
    let l2 = l * l;
    let end = (l2 - a2) * (l2 - a2) / (4.0 * a2);
    let adjacent = end - l2 * (l2 - a2) / (2.0 * a2);
    let x = [end, adjacent, end + 2.0 * l2 / 3.0, adjacent, end];
    let y = [1.0, 0.0, -1.0 / 3.0, 0.0, 1.0];
    polynomial(4, 4, |i, j| [
        l * (i as f64 / 2.0 - 1.0), b * (j as f64 / 2.0 - 1.0), x[i] + b * b * y[j],
    ])
}

fn plane(max_u: f64) -> Surface {
    plane_at(max_u, 0.)
}

fn plane_at(max_u: f64, z: f64) -> Surface {
    let domain = Extent2d::from_bounds(-3., -3., max_u, 3.);
    let support = Plane::new(Vec3::new(0., 0., z), Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.), Vec2::new(1., 1.), &domain);
    let _ = support.natural_uv_domain();
    Surface::from(support)
}

fn crossing_and_contact(a: f64, l: f64, b: f64) -> Result<Surface, Box<dyn Error>> {
    let linear = [-1., -1. / 3., 1. / 3., 1.];
    let square = [1., -1. / 3., -1. / 3., 1.];
    let cube = [-1., 1., -1., 1.];
    polynomial(3, 3, |i, j| {
        let x = l * linear[i];
        let z = 1e8 * (l * l * l * cube[i] - 2.0 * a * l * l * square[i] + a * a * x + x * b * b * square[j]);
        [x, b * linear[j], z]
    })
}

fn observe(k: &Kernel, key: &str, first: &Surface, second: &Surface) -> Result<(), Box<dyn Error>> {
    observe_with_crossing(k, key, first, second, false)
}

fn observe_with_crossing(k: &Kernel, key: &str, first: &Surface, second: &Surface, crossing_allowed: bool) -> Result<(), Box<dyn Error>> {
    let a = first.natural_uv_domain_with_nurb(k)?;
    let b = second.natural_uv_domain_with_nurb(k)?;
    let result = first.global_surface_intersect(k, &a, second, &b, [true, true], Some(1e-6), None)?;
    let mut contacts = Vec::new();
    let mut crossings = Vec::new();
    for (i, curve) in result.curves_3d.iter().enumerate() {
        if crossing_allowed && result.curve_types[i] == TsectCurveType::Crossing {
            let interval = curve.natural_interval();
            let first = curve.evaluate_point(k, interval.min())?;
            let second = curve.evaluate_point(k, interval.max())?;
            let (a, b) = if first.y < second.y { (first, second) } else { (second, first) };
            crossings.push([a.x, a.y, a.z, b.x, b.y, b.z]);
            continue;
        }
        assert_eq!(result.curve_types[i], TsectCurveType::Touching);
        assert!(curve.is_degenerate(k, 1e-12, None)?);
        let point = curve.evaluate_point(k, 0.)?;
        let first_uv = result.surface1_uv_curves[i].as_ref().ok_or("Missing first UV")?.evaluate_point(k, 0.)?;
        let second_uv = result.surface2_uv_curves[i].as_ref().ok_or("Missing second UV")?.evaluate_point(k, 0.)?;
        contacts.push([point.x, point.y, point.z, first_uv.x, first_uv.y, second_uv.x, second_uv.y, result.deviations[i]]);
    }
    contacts.sort_by(|a, b| a[0].total_cmp(&b[0]));
    print!("{key}\t{}", contacts.len());
    for contact in contacts {
        for value in contact { print!("\t{value:.17e}"); }
    }
    println!();
    if crossing_allowed {
        print!("{key}-crossings\t{}", crossings.len());
        for crossing in crossings {
            for value in crossing { print!("\t{value:.17e}"); }
        }
        println!();
    }
    Ok(())
}
