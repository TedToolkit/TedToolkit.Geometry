// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the closed-curve-at-a-vertex regression in SolidCore's topology/trimming_tools.rs.

use std::error::Error;

use solidcore::{Kernel, Vec3};
use solidcore::curve::curve::{Curve, CurveKind};
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::primitive::api_curve_ops::{offset_curve, order_curves};
use solidcore::primitive::api_curves::{create_analytic_circle, create_ellipse, create_line_segment};
use solidcore::topology::trimming_tools::order_curves_into_loops;

use super::iges_splines::emit_named_curve;
use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let horizontal = line(Vec3::ZERO, Vec3::new(6., 0., 0.))?;
    let vertical = line(Vec3::new(4., 1., -2.), Vec3::new(4., 1., 3.))?;
    let center = Vec3::new(4., -3., 2.);
    let circle = Curve::from(create_analytic_circle(&k, center, 3.)?);
    for (key, source, distance) in [
        ("horizontal", &horizontal, 0.8),
        ("vertical", &vertical, -0.7),
        ("circle", &circle, 0.4),
        ("collapse", &circle, -3.0005),
    ] {
        let result = offset_curve(&k, source, distance)?;
        let range = result.natural_interval();
        let mut row = vec![match result.kind() {
            CurveKind::Line(_) => 1.,
            CurveKind::Ellipse(_) => 2.,
            CurveKind::BSpline(_) => 3.,
            _ => 0.,
        }];
        for fraction in [0., 0.2, 0.5, 0.8, 1.] {
            let point = result.evaluate_point(&k, range.evaluate(fraction))?;
            row.extend([point.x, point.y, point.z]);
        }
        print_row(&format!("portable-offset-{key}"), row);
    }

    let spline = Curve::from(make_spline(3, &[
        Vec3::ZERO, Vec3::new(1., 2., 0.), Vec3::new(3., 2.8, 0.), Vec3::new(4., 1., 0.),
    ], &[0., 1.], &[4, 4])?);
    let ellipse = Curve::from(create_ellipse(&k, center, 3., 1.5)?);
    for (key, source, distance) in [("spline", spline, -0.25), ("ellipse", ellipse, 0.35)] {
        let mut result = offset_curve(&k, &source, distance)?;
        let CurveKind::BSpline(curve) = result.kind_mut() else {
            return Err(format!("{key} offset did not return a spline").into());
        };
        emit_named_curve(&format!("portable-offset-{key}"), curve.get_or_create_gw_nurb()?)?;
    }
    let corner = Curve::from(make_spline(1, &[Vec3::ZERO, Vec3::X, Vec3::new(1., 1., 0.)],
        &[0., 0.5, 1.], &[2, 1, 2])?);
    print_row("portable-offset-refusals", [
        flag(offset_curve(&k, &circle, -3.01).is_err()),
        flag(offset_curve(&k, &corner, 0.25).is_err()),
    ]);

    let square = square()?;
    let triangle = Curve::from(make_spline(1, &[
        Vec3::ZERO, Vec3::new(2., 1., 0.), Vec3::new(1., 2., 0.), Vec3::ZERO,
    ], &[0., 1., 2., 3.], &[2, 1, 1, 2])?);
    let mut orders = vec![Vec::new()];
    for _ in 0..5 {
        orders = orders.into_iter().flat_map(|order| (0..5).filter_map(move |i| {
            if order.contains(&i) {
                return None;
            }
            let mut expanded = order.clone();
            expanded.push(i);
            Some(expanded)
        })).collect();
    }
    let mut checked = 0;
    for order in orders.iter().filter(|order| order[0] != 4) {
        let input = order.iter().map(|&i| {
            if i == 4 { triangle.clone() } else { square[i].clone() }
        }).collect::<Vec<_>>();
        let result = order_curves_into_loops(&k, &input, 1e-6)?;
        result.status()?;
        let actual = result.ordered.iter().map(|&i| order[i]).collect::<Vec<_>>();
        let wanted = [0, 1, 2, 3, 4];
        if result.loop_counts != [5] || !(0..4).any(|start| {
            actual.iter().copied().eq(wanted.iter().copied().cycle().skip(start).take(5))
        }) {
            return Err(format!("unexpected touching sequence {order:?}: {actual:?}").into());
        }
        let triangle_position = actual.iter().position(|&i| i == 4).unwrap();
        if result.orients[triangle_position] == result.orients[0] ||
            order_curves(&k, &input)? != result.ordered {
            return Err(format!("unexpected touching orientation or API order {order:?}").into());
        }
        checked += 1;
    }
    print_row("portable-loops-touching", [f64::from(checked)]);

    let mut collapsed = Vec::new();
    for top in [1e-9, 1e-7, 9.9e-7] {
        let rim = Vec3::new(top, 0., 1.);
        let profile = [line(Vec3::X, rim)?, line(Vec3::ZERO, Vec3::X)?,
            line(Vec3::ZERO, Vec3::Z)?, line(rim, Vec3::Z)?];
        for tolerance in [1e-6, 1e-5] {
            let result = order_curves_into_loops(&k, &profile, tolerance)?;
            result.status()?;
            collapsed.extend(result.ordered.iter().zip(&result.orients).flat_map(|(&index, &orientation)| {
                [index as f64, flag(orientation != result.orients[0])]
            }));
        }
    }
    print_row("portable-loops-collapsed", collapsed);

    let disjoint = Curve::from(create_analytic_circle(&k, Vec3::new(8., 1., 0.), 1.)?);
    let mixed = [square[2].clone(), disjoint.clone(), square[0].clone(), square[3].clone(), square[1].clone()];
    let indices = order_curves(&k, &mixed)?;
    let result = order_curves_into_loops(&k, &mixed, 1e-5)?;
    result.status()?;
    print_row("portable-loops-mixed", indices.iter().chain(&result.loop_counts).map(|&i| i as f64));
    let elevated = Curve::from(create_analytic_circle(&k, Vec3::new(8., 1., 1.), 1.)?);
    print_row("portable-loops-refusals", [
        flag(order_curves(&k, &square[..3]).is_err()),
        flag(order_curves(&k, &[disjoint.clone(), elevated]).is_err()),
        flag(order_curves(&k, &[disjoint]).is_err()),
    ]);
    Ok(())
}

fn flag(value: bool) -> f64 {
    f64::from(u8::from(value))
}

fn square() -> Result<[Curve; 4], solidcore::SolidError> {
    let points = [Vec3::ZERO, Vec3::new(4., 0., 0.), Vec3::new(4., 4., 0.), Vec3::new(0., 4., 0.)];
    Ok([line(points[0], points[1])?, line(points[1], points[2])?,
        line(points[2], points[3])?, line(points[3], points[0])?])
}

fn line(start: Vec3, end: Vec3) -> Result<Curve, solidcore::SolidError> {
    Ok(Curve::from(create_line_segment(start, end)?))
}

fn make_spline(degree: usize, points: &[Vec3], knots: &[f64], multiplicities: &[usize]) -> Result<BSplineCurve, solidcore::SolidError> {
    BSplineCurve::create_canonical(&CanonicalData {
        dim: 3, degree, control_points: points, form: BSplineCurveForm::Unspecified,
        knots, knot_multiplicities: multiplicities, knot_type: KnotType::Unspecified,
        weights: None, trim: None,
    })
}
