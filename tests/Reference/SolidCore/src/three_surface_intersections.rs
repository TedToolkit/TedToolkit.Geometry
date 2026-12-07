// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Calls LocalSurfaceSurfaceIntersect in surface/surface/p3.rs.

use solidcore::{
    Kernel,
    geom::extent2d::Extent2d,
    math::{Point2, Vec3},
    nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic},
    surface::{plane::Plane, surface::Surface},
};

fn main() -> solidcore::Result<()> {
    let kernel = Kernel::default();
    let broad = Extent2d::from_bounds(-2., -2., 3., 3.);
    let unit = Extent2d::from_bounds(0., 0., 1., 1.);
    let clipped = Extent2d::from_bounds(-2., -2., 3., 0.1);
    let xy = plane(Vec3::new(0., 0., 0.5), Vec3::X, Vec3::Y, &broad);
    let xz = plane(Vec3::new(0., -0.25, 0.), Vec3::X, Vec3::Z, &broad);
    let yz = plane(Vec3::new(0.75, 0., 0.), Vec3::Y, Vec3::Z, &broad);
    let x_cut = plane(Vec3::new(0.4, 0., 0.), Vec3::Y, Vec3::Z, &broad);
    let y_cut = plane(Vec3::new(0., 0.6, 0.), Vec3::X, Vec3::Z, &broad);
    let owned = plane(Vec3::ZERO, Vec3::Y, Vec3::Z, &broad);
    let crossing = plane(Vec3::new(0., 0., 1.), Vec3::X, Vec3::Y, &broad);
    let curved_crossing = edge_graph()?;
    let adjacent = plane(Vec3::ZERO, Vec3::X, Vec3::Z, &broad);
    let bowl = graph(false, false)?;
    let rational = graph(true, false)?;
    let collapsed = graph(false, true)?;

    for (key, surfaces, domains, seeds) in [
        ("planes", [&xy, &xz, &yz], [&broad; 3], [[0.7, -0.2], [0.8, 0.6], [-0.3, 0.55]]),
        ("bowl", [&bowl, &x_cut, &y_cut], [&unit, &broad, &broad], [[0.31, 0.7], [0.54, 0.5], [0.38, 0.6]]),
        ("rational", [&rational, &x_cut, &y_cut], [&unit, &broad, &broad], [[0.31, 0.4], [0.54, 0.5], [0.38, 0.6]]),
        ("reordered", [&y_cut, &rational, &x_cut], [&broad, &unit, &broad], [[0.38, 0.6], [0.31, 0.4], [0.54, 0.5]]),
        ("clipped", [&bowl, &x_cut, &y_cut], [&unit, &broad, &clipped], [[0.31, 0.7], [0.54, 0.5], [0.38, 0.]]),
        ("collapsed", [&collapsed, &x_cut, &y_cut], [&unit, &broad, &broad], [[0.31, 0.7], [0.54, 0.5], [0.38, 0.6]]),
        ("edge-face", [&owned, &crossing, &adjacent], [&broad; 3], [[0., 1.00004], [0., 0.], [0., 1.00002]]),
        ("edge-freeform", [&owned, &curved_crossing, &adjacent], [&broad; 3], [[0., 1.00004], [0., 0.], [0., 1.00002]]),
    ] {
        let [a, b, c] = surfaces;
        let [ar, br, cr] = domains;
        let [s, t, u] = seeds.map(|[x, y]| Point2::new(x, y));
        match a.local_surface_surface_intersect(&kernel, ar, b, br, c, cr, s, t, u) {
            Ok(Some(hit)) => {
                let p = a.evaluate_point(&kernel, hit.uv1)?;
                print!("{key}\t1");
                for value in [p.x, p.y, p.z, hit.uv1.x, hit.uv1.y, hit.uv2.x, hit.uv2.y, hit.uv3.x, hit.uv3.y, hit.distance] {
                    print!("\t{value:.17e}");
                }
                println!();
            }
            Ok(None) => println!("{key}\t0"),
            Err(_) => println!("{key}\t-1"),
        }
    }
    Ok(())
}

fn plane(origin: Vec3, u: Vec3, v: Vec3, bounds: &Extent2d) -> Surface {
    Surface::from(Plane::new(origin, u, v, Point2::new(1., 1.), bounds))
}

fn graph(rational: bool, collapsed: bool) -> solidcore::Result<Surface> {
    let controls = (0..=2).map(|i| (0..=2).map(|j| {
        let point = Vec3::new(i as f64 / 2., if collapsed { 0. } else { j as f64 / 2. },
            if collapsed { 0. } else { f64::from((i == 2) as u8 + (j == 2) as u8) });
        let weight = if rational { 2_f64.powi(i) * 3_f64.powi(j) } else { NOW };
        CPoint::weighted(point, weight)
    }).collect()).collect();
    let knots = || vec![0., 0., 0., 1., 1., 1.];
    let surface = srf_basic::Surface::new(controls, 2, 2, knots(), knots())?;
    Ok(Surface::from(BSplineSurface::from_nurb(surface, false)))
}

fn edge_graph() -> solidcore::Result<Surface> {
    let controls = [-2., 3.].map(|x| [-2., 0.5, 3.].into_iter().zip([4., -6., 9.])
        .map(|(y, h)| CPoint::new(x, y, 1. + 0.01 * h, NOW)).collect()).to_vec();
    let surface = srf_basic::Surface::new(controls, 1, 2, vec![-2., -2., 3., 3.], vec![-2., -2., -2., 3., 3., 3.])?;
    Ok(Surface::from(BSplineSurface::from_nurb(surface, false)))
}
