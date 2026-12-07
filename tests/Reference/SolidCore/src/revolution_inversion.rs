// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Repeats the two-sided profile inversion from surface/surf_of_revolution/p1.rs.

use solidcore::{Kernel, Point3, Vec3};
use solidcore::curve::curve::Curve;
use solidcore::curve::line::Line;
use solidcore::error::surface::SurfaceFailure;
use solidcore::geom::{axis2_placement::Axis2Placement, extent2d::Extent2d, vector2d::Point2};
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::surface::{cone::Cone, sphere::Sphere, surface::Surface, torus::{Torus, TorusOptions}};
use solidcore::surface::surf_of_revolution::SurfOfRevolution;
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let start = Point3::new(-2., 0., -3.);
    let end = Point3::new(2., 0., 1.);
    for (key, window, target, hint) in [
        ("positive", [0., 360.], Point3::new(0., 2., 1.), None),
        ("negative", [0., 360.], Point3::new(0., -2., -3.), None),
        ("negative-seam", [0., 360.], start, None),
        ("high-seam", [0., 360.], end, Some(Point2::new(310., 1.))),
        ("near-seam", [0., 360.], Point3::new(2., -5e-10, 1.), None),
        ("pole", [0., 360.], Point3::new(0., 0., -1.), None),
        ("window-copy", [300., 430.], Point3::new(2_f64.sqrt(), 2_f64.sqrt(), 1.), None),
        ("off-meridian", [0., 360.], Point3::ZERO, None),
        ("outside-sweep", [300., 430.], Point3::new(0., 2., 1.), None),
        ("off-profile", [0., 360.], Point3::new(0., 2., 1.1), None),
    ] {
        let mut generator = if key == "off-meridian" {
            Line::from_points(Point3::new(2., 1., 0.), Point3::new(4., 2., 3.), 3)
        } else {
            Line::from_points(start, end, 3)
        };
        generator.make_nurb()?;
        let v = generator.step_interval();
        let domain = Extent2d::from_bounds(window[0], v.min(), window[1], v.max());
        let mut surface = SurfOfRevolution::new(&k, Curve::from(generator), Vec3::ZERO, Vec3::X, Vec3::Y, domain, false)?;
        surface.make_nurb(&k)?;
        let target = if key == "off-meridian" { surface.evaluate_step_point(&k, Point2::new(36., 0.4))? } else { target };
        match surface.step_inversion(&k, &domain, target, 1e-9, hint) {
            Ok((uv, location)) => println!("{key}\t1\t{:.17e}\t{:.17e}\t{}", uv.x, uv.y, location as u8),
            Err(err) if key == "outside-sweep" && matches!(err.surface_failure(), Some(SurfaceFailure::OutsideDomain(_))) => println!("{key}\t0"),
            Err(err) if key == "off-profile" && matches!(err.surface_failure(), Some(SurfaceFailure::OffSurface(_))) => println!("{key}\t0"),
            Err(error) => return Err(error.into()),
        }
    }
    unbounded(&k)
}

fn unbounded(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let profile = BSplineCurve::create_canonical(&CanonicalData {
        dim: 3,
        degree: 2,
        control_points: &[Point3::new(2., 0., 0.), Point3::new(3., 0., 1.), Point3::new(5., 0., 2.)],
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &[3, 3],
        knots: &[0., 1.],
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })?;
    let mut spline = SurfOfRevolution::new(k, Curve::from(profile), Vec3::ZERO, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(300., 0., 430., 1.), false)?;
    spline.make_nurb(k)?;
    let mut line = Line::from_points(Point3::new(-2., 0., -3.), Point3::new(2., 0., 1.), 3);
    line.make_nurb()?;
    let mut revolved_line = SurfOfRevolution::new(k, Curve::from(line), Vec3::ZERO, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(0., 0., 360., 1.), false)?;
    revolved_line.make_nurb(k)?;
    let cylinder = Cone::new_cylinder_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 2., 300., 430., 2., false, false, false);
    let cone = Cone::new_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 2., 3., 0., 360., 2., false, false, false);
    let placement = Axis2Placement::new(Vec3::ZERO, Vec3::X, Vec3::Y);
    let torus = Torus::create_canonical(k, &placement, 4., 1., TorusOptions::default(), None)?;
    let sphere = Sphere::create_canonical(k, &placement, 2.)?;
    let spline = Surface::from(spline);
    let revolved_line = Surface::from(revolved_line);
    let cylinder = Surface::from(cylinder);
    let cone = Surface::from(cone);
    let torus = Surface::from(torus);
    let sphere = Surface::from(sphere);
    for (key, surface, target) in [
        ("unbounded-above", &spline, Point3::new(0., 6.29, 2.6)),
        ("unbounded-below", &spline, Point3::new(-1.49, 0., -0.6)),
        ("unbounded-spline-sweep", &spline, Point3::new(0., 3.25, 1.)),
        ("unbounded-off-spline", &spline, Point3::new(0., 6.29, 2.7)),
        ("unbounded-negative-side", &revolved_line, Point3::new(0., -3., -4.)),
        ("unbounded-near-upper", &revolved_line, Point3::new(2., -5e-10, 1.)),
        ("unbounded-cylinder", &cylinder, Point3::new(0., 2., -4.)),
        ("unbounded-far-cone", &cone, Point3::new(0., -1., -6.)),
        ("unbounded-torus", &torus, Point3::new(0., 4., -1.)),
        ("unbounded-sphere-pole", &sphere, Point3::new(0., 0., -2.)),
    ] {
        match surface.step_inversion_unbounded(k, target, 1e-9) {
            Ok((uv, location)) if !matches!(key, "unbounded-above" | "unbounded-below" | "unbounded-off-spline") =>
                println!("{key}\t1\t{:.17e}\t{:.17e}\t{}", uv.x, uv.y, location as u8),
            Err(err) if matches!(key, "unbounded-above" | "unbounded-below" | "unbounded-off-spline")
                && matches!(err.surface_failure(), Some(SurfaceFailure::OffSurface(_))) =>
                println!("{key}\t0"),
            other => return Err(format!("{key}: {other:?}").into()),
        }
    }
    Ok(())
}
