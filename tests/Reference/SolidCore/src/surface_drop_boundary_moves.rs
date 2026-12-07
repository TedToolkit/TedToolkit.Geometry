// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::geom::extent2d::Extent2d;
use solidcore::intersect::surface_drop_lib::boundary_moves::{MoveBound, fix_boundary_curves_bounded};
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::math::CPoint;
use solidcore::surface::offset_surface::OffsetSurface;
use solidcore::surface::surface::Surface;
use solidcore::{Kernel, Point3};
use std::error::Error;

const DOMAIN: Extent2d = Extent2d::from_bounds(0., 0., 1., 1.);

fn plane(scale: f64) -> Result<Surface, Box<dyn Error>> {
    let row = |x| vec![CPoint::new(x, 0., 0., 1.), CPoint::new(x, scale, 0., 1.)];
    Ok(Surface::from(BSplineSurface::from_data(
        1, 1, 1, 1, 3, 3, &[row(0.), row(scale)],
        &[0., 0., 1., 1.], &[0., 0., 1., 1.],
    )?))
}

fn side_point(side: usize, along: f64, across: f64) -> Point3 {
    match side {
        0 => Point3::new(along, across, 0.),
        1 => Point3::new(along, 1. - across, 0.),
        2 => Point3::new(across, along, 0.),
        _ => Point3::new(1. - across, along, 0.),
    }
}

fn capture(k: &Kernel, key: &str, surface: &Surface, mut polygon: Vec<Point3>, knots: &[f64], budget: f64)
    -> Result<(), Box<dyn Error>> {
    let bound = MoveBound::of(k, surface, budget).ok_or("missing boundary-move bound")?;
    let result = fix_boundary_curves_bounded(k, &mut polygon, knots, &DOMAIN, 1e-6, 1e-6, &bound);
    print!("{key}\t{}\t{:.17e}", u8::from(result.is_ok()), bound.spent());
    if result.is_ok() {
        for q in polygon {
            print!("\t{:.17e}\t{:.17e}", q.x, q.y);
        }
    }
    println!();
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    for (case, scale, budget, end, a, knot, b) in [
        ("isoline", 10., 1e-5, 2., (0.4, 1e-7), (0.5, 0.5e-6), (0.6, -1e-7)),
        ("shallow", 100., 1e-5, 9.05, (0.45, 9e-6), (0.5, 1e-7), (0.501, 1e-7)),
        ("tight", 100., 1e-12, 2., (0.45, 9e-6), (0.5, 1e-7), (0.55, 5e-6)),
        ("outside", 100., 1e-2, 2., (0.45, -1e-5), (0.5, 1e-7), (0.55, 5e-6)),
        ("refused", 100., 1e-6, 2., (0.45, -1e-5), (0.5, 1e-7), (0.55, 5e-6)),
        ("negative", 10., -1e-3, 2., (0.4, 1e-4), (0.5, 0.), (0.6, 2e-4)),
    ] {
        let support = plane(scale)?;
        for side in 0..4 {
            let poly = [(0.1, 0.3), (0.2, 0.2), a, knot, b, (0.8, 0.2), (0.9, 0.3)];
            let poly = poly.map(|(x, y)| side_point(side, x, y)).into();
            capture(&k, &format!("{case}-{side}"), &support, poly,
                &[0., if case == "shallow" { 9. } else { 1. }, end], budget)?;
        }
    }

    let row = |x, z| vec![CPoint::new(x, 0., z, 1.), CPoint::new(x, 1., z, 1.)];
    let base = Surface::from(BSplineSurface::from_data(
        2, 1, 1, 1, 4, 3, &[row(0., 0.5), row(0.5, 0.), row(1., 0.5)],
        &[0., 0., 0.5, 1., 1.], &[0., 0., 1., 1.],
    )?);
    let offset = Surface::from(OffsetSurface::new(&k, 0.1, base.clone(), true, 0)?);
    for (key, surface, start, end) in [
        ("fold-net", &base, 0.4, 0.7),
        ("fold-offset", &offset, 0.4, 0.7),
        ("fold-offset-local", &offset, 0.1, 0.4),
    ] {
        let poly = vec![
            Point3::new(start, 0., 0.),
            Point3::new(start + 0.1, -1e-5, 0.),
            Point3::new(end - 0.1, 0.2, 0.),
            Point3::new(end, 0.3, 0.),
        ];
        capture(&k, key, surface, poly, &[0., 1.], 1.)?;
    }
    Ok(())
}
