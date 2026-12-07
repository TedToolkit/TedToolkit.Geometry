// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{
    Kernel, Vec3,
    curve::{
        curve::{Curve, p8::curves_meet_at_most_once},
        projected_curve::{OwnsCurve, ProjectedCurve},
    },
    geom::{axis2_placement::Axis2Placement, extent1d::Extent1d},
    nurbs::{b_spline_curve::{BSplineCurve, ProjectionType}, b_spline_curve_n_lib::TrimMode,
        crv_basic::Curve as Nurb, math::{CPoint, NOW}},
    primitive::api_curves::create_ellipse,
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let source = Curve::from(BSplineCurve::from_nurb(Nurb::new(
        vec![CPoint::new(1., 2., 2., NOW), CPoint::new(1.5, 0., 3., NOW), CPoint::new(2., 1., 4., NOW)],
        2, vec![2., 2., 2., 5., 5., 5.],
    )?, 3, false));
    let origin = Vec3::new(0., 0., 1.);
    let mut placement = Axis2Placement::IDENTITY;
    placement.rotate_about_axis(std::f64::consts::FRAC_PI_2, Vec3::Z);
    placement.set_origin(Vec3::new(2., -1., 1.));
    for (name, kind, axis, auxiliary) in [
        ("parallel", ProjectionType::Parallel, Vec3::new(0., 2., 2.), None),
        ("rotation", ProjectionType::Rotation, Vec3::new(0., 0., 3.), Some(Vec3::new(2., 0., 1.))),
        ("perspective", ProjectionType::Perspective, Vec3::new(0., 0., 1.), Some(Vec3::ZERO)),
    ] {
        let projected = ProjectedCurve::new(source.clone(), Some(origin), Some(axis), auxiliary, kind, OwnsCurve::Yes)?;
        let parameter = 2.75;
        print_sample(&kernel, name, &projected, parameter, kind != ProjectionType::Perspective)?;

        for (label, scale) in [("rigid", None), ("scaled", Some(Vec3::new(2., 3., 0.5)))] {
            let mut transformed = projected.clone();
            transformed.transform(&kernel, &placement, scale)?;
            print_sample(&kernel, &format!("{label}-{name}"), &transformed, parameter, kind != ProjectionType::Perspective)?;
        }
    }

    let source = Nurb::new(vec![
        CPoint::new(0., 0., 1., NOW), CPoint::new(0.5, 0., 1., NOW), CPoint::new(1., 0., 1., NOW),
        CPoint::new(2., 0., 2., NOW), CPoint::new(3., 0., 3., NOW),
    ], 2, vec![2., 2., 2., 3., 3., 5., 5., 5.])?;
    let source = Curve::from(BSplineCurve::from_nurb(source, 3, false));
    let base = ProjectedCurve::new(source, Some(Vec3::ZERO), Some(Vec3::Z), None, ProjectionType::Parallel, OwnsCurve::Yes)?;
    let (knots, mults) = base.knots(&kernel, None)?;
    print!("edit-knots\t{}", base.number_natural_knots(&kernel)?);
    for (knot, count) in knots.iter().zip(mults) {
        print!("\t{knot:.17e}\t{count}");
    }
    println!();
    let (minimum, orders) = base.calculate_continuities(&kernel, std::f64::consts::PI / 180.)?;
    print!("edit-continuity\t{}", minimum as i32);
    for order in orders {
        print!("\t{}", order as i32);
    }
    println!();

    let mut edited = base.clone();
    edited.edit_parameterization(&kernel, &Extent1d::from_min_max(-3., 9.))?;
    print_sample(&kernel, "edit-domain", &edited, 0., true)?;
    let mut reversed = base.clone();
    let reflected = reversed.reverse_parameterization(&kernel, &Extent1d::from_min_max(2.25, 4.))?;
    println!("edit-reflected\t{:.17e}\t{:.17e}", reflected.min(), reflected.max());
    print_sample(&kernel, "edit-reversed", &reversed, 4.25, true)?;
    let mut trimmed = base.clone();
    trimmed.trim(&kernel, &mut Extent1d::from_min_max(2.5, 4.5), TrimMode::Silent)?;
    print_sample(&kernel, "edit-trimmed", &trimmed, 3.5, true)?;
    let mut nested = ProjectedCurve::new(Curve::from(base), Some(Vec3::new(0., 0.5, 0.)),
        Some(Vec3::Y), None, ProjectionType::Parallel, OwnsCurve::Yes)?;
    nested.transform(&kernel, &placement, None)?;
    print_sample(&kernel, "rigid-nested", &nested, 2.75, true)?;

    let a = create_ellipse(&kernel, Vec3::ZERO, 1., 1.)?;
    let b = create_ellipse(&kernel, Vec3::new(0.05, 0., 0.), 1., 1.)?;
    let arc_a = (a.convert_t_from_step_to_nurbs(&kernel, 0.3)?, a.convert_t_from_step_to_nurbs(&kernel, 2.9)?);
    let arc_b = (b.convert_t_from_step_to_nurbs(&kernel, 0.4)?, b.convert_t_from_step_to_nurbs(&kernel, 2.6)?);
    let project = |curve, direction| ProjectedCurve::new(curve, Some(origin), Some(direction), None,
        ProjectionType::Parallel, OwnsCurve::No).map(Curve::from);
    let a = Curve::from(a);
    let b = Curve::from(b);
    let first = project(a.clone(), Vec3::new(0., 0.5, 1.))?;
    let second = project(b.clone(), Vec3::new(0., 0.5, 1.))?;
    let full_a = (first.natural_interval().min(), first.natural_interval().max());
    let full_b = (second.natural_interval().min(), second.natural_interval().max());
    let edge_a = project(a, Vec3::new(1., 0., 0.))?;
    let edge_b = project(b, Vec3::new(1., 0., 0.))?;
    for (name, a, range_a, b, range_b) in [
        ("conic-single", &first, arc_a, &second, arc_b),
        ("conic-double", &first, full_a, &second, full_b),
        ("conic-edge-on", &edge_a, arc_a, &edge_b, arc_b),
    ] {
        println!("{name}\t{}\t{}", u8::from(curves_meet_at_most_once(&kernel, a, range_a, b, range_b)),
            u8::from(curves_meet_at_most_once(&kernel, b, range_b, a, range_a)));
    }
    Ok(())
}

fn print_sample(kernel: &Kernel, name: &str, curve: &ProjectedCurve, t: f64, include_derivatives: bool)
    -> Result<(), Box<dyn Error>>
{
    let domain = curve.natural_interval();
    print!("{name}\t{:.17e}\t{:.17e}", domain.min(), domain.max());
    let print_vector = |v: Vec3| print!("\t{:.17e}\t{:.17e}\t{:.17e}", v.x, v.y, v.z);
    print_vector(curve.evaluate_point(kernel, t)?);
    if include_derivatives {
        for &v in curve.evaluate(kernel, t, 2, false, false)?.iter().skip(1) {
            print_vector(v);
        }
    }
    println!();
    Ok(())
}
