// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::curve::curve::Curve;
use solidcore::curve::line::Line;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent2d::Extent2d;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::surface::surface::p1::get_surface_cache;
use solidcore::surface::surface::p4::NoObject;
use solidcore::surface::surface::Surface;
use solidcore::{Kernel, Point3};
use std::error::Error;

fn sheared_plane() -> Result<Surface, Box<dyn Error>> {
    let net: Vec<_> = [0., 1. / 3., 2. / 3., 1., 2., 3., 4.]
        .map(|x| vec![CPoint::new(x, 0., 0., NOW), CPoint::new(x + 1., 2., 0., NOW)])
        .into();
    let u = [0., 0., 0., 0., 1., 1., 1., 2., 2., 2., 2.];
    let v = [0., 0., 2., 2.];
    Ok(Surface::from(BSplineSurface::from_data(
        6, 1, 3, 1, 10, 3, &net, &u, &v,
    )?))
}

fn roof() -> Result<Surface, Box<dyn Error>> {
    let row = |x, z| vec![CPoint::new(x, 0., z, NOW), CPoint::new(x, 1., z, NOW)];
    Ok(Surface::from(BSplineSurface::from_data(
        2, 1, 1, 1, 4, 3, &[row(0., 0.), row(1., 1.), row(2., 0.)],
        &[0., 0., 0.5, 1., 1.], &[0., 0., 1., 1.],
    )?))
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let surface = sheared_plane()?;
    let domain = Extent2d::from_bounds(0., 0., 2., 2.);
    let interval = Extent1d::from_min_max(0., 3.);
    for (key, knots, multiplicities) in [
        ("drop-one-span", &[0., 3.][..], &[2, 2][..]),
        ("drop-two-spans", &[0., 2.5, 3.][..], &[2, 1, 2][..]),
    ] {
        let points: Vec<_> = knots
            .iter()
            .map(|&t| Point3::new(1.6 + 0.05 * t, 0.2 + 0.5 * t, 1e-7))
            .collect();
        let source = Curve::from(BSplineCurve::create_canonical(&CanonicalData {
            dim: 3,
            degree: 1,
            control_points: &points,
            form: BSplineCurveForm::Unspecified,
            knot_multiplicities: multiplicities,
            knots,
            knot_type: KnotType::Unspecified,
            weights: None,
            trim: None,
        })?);
        let drop = surface.drop_curve::<NoObject>(
            &k, &domain, &source, &interval, 1e-6, true, None, true,
        )?;
        let trace = drop.uv_curves.first().ok_or("no UV trace")?;
        let (knots, _) = trace.knots(&k, None)?;
        let t = *knots.get(1).ok_or("no trace split")?;
        let point = trace.evaluate_point(&k, t)?;
        let arriving = trace.evaluate(&k, t, 1, false, true)?[1];
        let leaving = trace.evaluate(&k, t, 1, true, true)?[1];
        println!("{key}\t{}\t{:.17e}\t{t:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            drop.uv_curves.len(), drop.max_approx_dev, point.x, point.y, arriving.x, arriving.y, leaving.x, leaving.y);
    }
    let domain = Extent2d::from_bounds(0., 0., 1., 1.);
    let interval = Extent1d::from_min_max(0., 1.);
    let uv = Curve::from(Line::from_points(
        Point3::new(0.1, 0.2, 0.),
        Point3::new(0.9, 0.8, 0.),
        2,
    ));
    for (key, doing_boolean) in [("lift-roof", false), ("lift-roof-treeless", true)] {
        k.context.set_doing_boolean(doing_boolean);
        let surface = roof()?;
        if doing_boolean {
            let cache = get_surface_cache::<()>(&k, &surface, None)?;
            assert!(cache.tree().is_none());
            assert!(cache.u_continuities().is_empty());
        }
        let lift = surface.lift_curve(&k, &domain, &uv, &interval, 1e-6, false)?;
        let range = lift.curve.natural_interval();
        print!("{key}\t{:.17e}", lift.max_approx_dev);
        for fraction in [0., 0.25, 0.5, 0.75, 1.] {
            let p = lift.curve.evaluate_point(&k, range.evaluate(fraction))?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
        }
        println!();
    }
    Ok(())
}
