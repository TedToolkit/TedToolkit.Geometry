// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays trim regressions in nurbs/b_spline_curve_n_lib.rs and degenerate-span removal.

use solidcore::{
    Kernel, Vec3,
    curve::{crv_on_surf::CrvOnSurf, curve::Curve, projected_curve::{OwnsCurve, ProjectedCurve}},
    geom::{extent1d::Extent1d, extent2d::Extent2d},
    nurbs::{b_spline_curve::{BSplineCurve, ProjectionType}, b_spline_curve_n_lib::TrimMode,
        crv_basic::Curve as Nurb, math::{CPoint, NOW}},
    primitive::api_primitives::create_plane_surface,
    surface::surface::Surface,
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    for (name, min, max, radius, inserted) in [
        ("snap-lower-bound", -5e-11, 0.75, 16., None),
        ("snap-upper-bound", 0.2, 1. + 1e-10, 16., None),
        ("snap-tight-knot", 0.5 - 1e-11, 0.75, 16., None),
        ("snap-retain-short-domain", 0.5 - 4e-11, 0.5 + 4e-11, 16., None),
        ("snap-covered", -1., 2., 16., None),
        ("pole-from-left-keep-head", 0.5 - 1e-8, 0.9, 16., None),
        ("pole-from-left-keep-tail", 0.1, 0.5 - 1e-8, 16., None),
        ("pole-from-right-keep-head", 0.5 + 1e-8, 0.9, 16., None),
        ("pole-from-right-keep-tail", 0.1, 0.5 + 1e-8, 16., None),
        ("keep-rational-head", 0.5 - 1e-7, 0.9, 16., None),
        ("keep-rational-tail", 0.1, 0.5 + 1e-7, 16., None),
        ("pole-to-nearer-knot", 0.5 + 1.5e-9, 0.9, 16., Some(0.5 + 2e-9)),
        ("pole-after-short-span", 0.5 + 3e-9, 0.9, 16., Some(0.5 + 2e-9)),
        ("pole-on-tiny-curve", 0.48, 0.9, 1e-6, None),
    ] {
        let mut concrete = half_circle(radius)?;
        if let Some(knot) = inserted {
            concrete.insert_one_knot(knot, 1)?;
        }
        let mut projection = ProjectedCurve::new(Curve::from(concrete), Some(Vec3::Z), Some(Vec3::Z), None,
            ProjectionType::Parallel, OwnsCurve::Yes)?;
        let mut only = Extent1d::from_min_max(min, max);
        projection.trim(&kernel, &mut only, TrimMode::IntervalOnly)?;
        let unchanged = projection.natural_interval();
        let mut trimmed = Extent1d::from_min_max(min, max);
        projection.trim(&kernel, &mut trimmed, TrimMode::Silent)?;
        let domain = projection.natural_interval();
        let (knots, _) = projection.knots(&kernel, None)?;
        print!("{name}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{}",
            only.min(), only.max(), unchanged.min(), unchanged.max(), domain.min(), domain.max(), knots.len());
        for t in [domain.min(), domain.mid(), domain.max()] {
            print_vector(projection.evaluate_point(&kernel, t)?);
        }
        println!();
    }

    let original = half_circle(16.)?;
    for (name, min, max) in [("outside-below", -1e-6, 0.9), ("outside-above", 0.1, 1. + 1e-6),
        ("collapsed", 0.5 - 1e-13, 0.5 + 1e-13)] {
        let mut copy = original.clone();
        let ok = copy.trim(&kernel, &mut Extent1d::from_min_max(min, max), TrimMode::IntervalOnly).is_ok();
        println!("{name}\t{}", u8::from(ok));
    }

    for (name, dimension, zone, preserve, at_start, gap) in [
        ("polynomial-head", 3, 1e-5, false, true, 1e-8),
        ("polynomial-tail", 3, 1e-5, false, false, 1e-8),
        ("polynomial-tight-zone", 3, 1e-9, false, true, 1e-8),
        ("uv-default", 2, 1e-5, false, true, 5e-8),
        ("uv-preserved-head", 2, 1e-5, true, true, 5e-8),
        ("uv-preserved-tail", 2, 1e-5, true, false, 5e-8),
        ("uv-preserved-pole", 2, 1e-5, true, true, 1e-8),
    ] {
        let mut k = Kernel::default();
        k.tolerances.zone_tol_3d = zone;
        k.fixes.bspline_trim_preserves_uv_spans = preserve;
        let points = vec![CPoint::new(0.,0.,0.,NOW), CPoint::new(10.,20.,0.,NOW), CPoint::new(30.,30.,0.,NOW),
            CPoint::new(40.,10.,0.,NOW), CPoint::new(60.,0.,0.,NOW)];
        let spline = Curve::from(quadratic(points, dimension)?);
        let mut interval = if at_start { Extent1d::from_min_max(0.5 - gap, 0.9) }
            else { Extent1d::from_min_max(0.1, 0.5 + gap) };
        let mut trace;
        let mut direct;
        let spline = if dimension == 2 {
            let support = Surface::from(create_plane_surface(Vec3::ZERO, 60., 40.)?);
            trace = CrvOnSurf::new(&k, spline, support, Some(Extent2d::from_bounds(0., 0., 60., 40.)), 3)?;
            trace.trim(&k, &mut interval, TrimMode::Silent)?;
            trace.uv_curve()
        } else {
            direct = spline;
            direct.trim(&k, &mut interval, TrimMode::Silent)?;
            &direct
        };
        let knots = spline.knots(&k, None)?.0;
        print!("{name}\t{:.17e}\t{:.17e}\t{}", interval.min(), interval.max(), knots.len());
        for t in [interval.min(), interval.mid(), interval.max()] {
            print_vector(spline.evaluate_point(&k, t)?);
        }
        println!();
    }
    for (name, coordinates) in [
        ("remove-head", &[0., 1e-6, 1., 2.][..]),
        ("remove-tail", &[0., 1., 2., 2. + 2e-6]),
        ("remove-interior", &[0., 1., 1. + 2e-6, 2.]),
        ("remove-multiple", &[0., 1e-6, 1., 1. + 2e-6, 2., 2. + 1e-6]),
    ] {
        let last = coordinates.len() - 1;
        let mut knots = vec![0.];
        knots.extend((0..=last).map(|i| i as f64 / last as f64));
        knots.push(1.);
        let curve = Nurb::new(coordinates.iter().map(|&x| CPoint::new(x, 0., 0., NOW)).collect(), 1, knots)?;
        let splices = curve.degen_segs(1e-5)?;
        let removal = curve.remove_degen_segs(1e-5)?.ok_or("expected degenerate spans")?;
        let spline = BSplineCurve::from_nurb(removal.curve, 3, false);
        let knots = spline.knots(None)?.0;
        print!("{name}\t{}\t{}\t{}", splices.len(), removal.removed, knots.len());
        for knot in knots {
            print!("\t{knot:.17e}");
        }
        for t in [0., 0.25, 0.5, 0.75, 1.] {
            print!("\t{:.17e}", spline.evaluate_point(t)?.x);
        }
        println!();
    }
    Ok(())
}

fn print_vector(v: Vec3) {
    print!("\t{:.17e}\t{:.17e}\t{:.17e}", v.x, v.y, v.z);
}

fn quadratic(points: Vec<CPoint>, dim: u64) -> Result<BSplineCurve, Box<dyn Error>> {
    Ok(BSplineCurve::from_nurb(Nurb::new(points, 2, vec![0.,0.,0.,0.5,0.5,1.,1.,1.])?, dim, false))
}

fn half_circle(radius: f64) -> Result<BSplineCurve, Box<dyn Error>> {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    quadratic(vec![
        CPoint::new(radius, 0., 0., 1.), CPoint::new(radius*w, radius*w, 0., w), CPoint::new(0., radius, 0., 1.),
        CPoint::new(-radius*w, radius*w, 0., w), CPoint::new(-radius, 0., 0., 1.),
    ], 3)
}
