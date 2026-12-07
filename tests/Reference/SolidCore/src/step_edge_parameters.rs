// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the original tests in SolidCore's curve/step_edge.rs.

use std::error::Error;

use solidcore::{Kernel, SolidError, Vec3};
use solidcore::curve::curve::Curve;
use solidcore::curve::hyperbola::Hyperbola;
use solidcore::curve::line::Line;
use solidcore::curve::parabola::Parabola;
use solidcore::curve::step_edge::{EdgeVertices, edge_interval};
use solidcore::geom::{axis2_placement::Axis2Placement, extent1d::Extent1d};
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::primitive::api_curves::{create_analytic_circle, create_ellipse};

const TOLERANCE: f64 = 1e-6;

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let circle = Curve::from(create_analytic_circle(&k, Vec3::ZERO, 2.)?);
    let x = Vec3::new(2., 0., 0.);
    let y = Vec3::new(0., 2., 0.);
    let arc = pair(x, y);
    let on_circle = |deg: f64| p(2. * deg.to_radians().cos(), 2. * deg.to_radians().sin());
    let seam = pair(on_circle(300.), on_circle(60.));
    for (name, vertices, sense) in [
        ("arc-forward", arc, true), ("arc-reverse", arc, false),
        ("seam-forward", seam, true), ("seam-reverse", seam, false),
        ("circle-full", EdgeVertices::Single(y), true), ("circle-full-reverse", EdgeVertices::Single(y), false),
        ("circle-two-equal", pair(x, x), true),
        ("gaps", pair(p(3., 0.), Vec3::new(0., 2., 1.)), true),
    ] {
        emit(&k, name, &circle, vertices, sense)?;
    }
    let ellipse = Curve::from(create_ellipse(&k, Vec3::ZERO, 3., 1.)?);
    let angle = std::f64::consts::FRAC_PI_4;
    emit(&k, "ellipse", &ellipse, pair(p(3. * angle.cos(), angle.sin()), p(-3., 0.)), false)?;

    let line = Curve::from(Line::infinite(Vec3::ZERO, x, 3, false));
    let row = pair(Vec3::X, p(5., 0.));
    emit(&k, "line", &line, row, true)?;
    emit(&k, "line-reverse", &line, pair(p(5., 0.), Vec3::X), false)?;
    emit(&k, "line-mismatch", &line, row, false)?;
    let parabola = Curve::from(Parabola::create_canonical(&Axis2Placement::IDENTITY, 1.));
    emit(&k, "parabola", &parabola, pair(p(1., -2.), p(2.25, 3.)), true)?;
    let hyperbola = Curve::from(Hyperbola::new(Vec3::ZERO, Vec3::X, Vec3::Y,
        Extent1d::from_min_max(-5., 5.), 2., 1., 3));
    let on_hyperbola = |t: f64| p(2. * t.cosh(), t.sinh());
    emit(&k, "hyperbola", &hyperbola, pair(on_hyperbola(0.5), on_hyperbola(-1.)), false)?;

    let spline = make_spline(1, &[Vec3::ZERO, p(4., 0.)], &[0., 1.], &[2, 2], None)?;
    emit(&k, "spline", &spline, pair(Vec3::X, p(4., 0.)), true)?;
    let rational = make_spline(2, &[Vec3::X, p(1., 1.), Vec3::Y], &[2., 5.], &[3, 3],
        Some(&[1., std::f64::consts::FRAC_1_SQRT_2, 1.]))?;
    let vertices = pair(rational.evaluate_point(&k, 2.75)?, rational.evaluate_point(&k, 4.)?);
    emit(&k, "rational", &rational, vertices, true)?;

    let closed = make_spline(1, &[Vec3::ZERO, p(4., 0.), p(4., 4.), p(0., 4.), Vec3::ZERO],
        &[0., 1., 2., 3., 4.], &[2, 1, 1, 1, 2], None)?;
    let middle = p(4., 4.);
    let crosses = pair(p(4., 2.), p(2., 0.));
    for (name, vertices, sense) in [
        ("closed-from-seam", pair(Vec3::ZERO, middle), true),
        ("closed-from-seam-reverse", pair(Vec3::ZERO, middle), false),
        ("closed-to-seam", pair(middle, Vec3::ZERO), true),
        ("closed-to-seam-reverse", pair(middle, Vec3::ZERO), false),
        ("closed-full", EdgeVertices::Single(Vec3::ZERO), true),
        ("closed-full-reverse", EdgeVertices::Single(Vec3::ZERO), false),
        ("closed-internal-reverse", crosses, false),
    ] {
        emit(&k, name, &closed, vertices, sense)?;
    }
    print_row("refusals", [
        code(edge_interval(&k, &closed, EdgeVertices::Single(middle), true, TOLERANCE)),
        code(edge_interval(&k, &closed, crosses, true, TOLERANCE)),
        code(edge_interval(&k, &line, EdgeVertices::Single(Vec3::X), true, TOLERANCE)),
        code(edge_interval(&k, &line, pair(Vec3::X, Vec3::X), true, TOLERANCE)),
        code(edge_interval(&k, &line, row, true, -1.)),
        code(edge_interval(&k, &line, row, true, f64::NAN)),
        code(edge_interval(&k, &line, pair(Vec3::X, p(f64::NAN, 0.)), true, TOLERANCE)),
    ]);
    Ok(())
}

fn emit(k: &Kernel, name: &str, curve: &Curve, vertices: EdgeVertices, sense: bool) -> Result<(), SolidError> {
    let result = edge_interval(k, curve, vertices, sense, TOLERANCE)?;
    print_row(name, [result.start, result.end, f64::from(u8::from(!result.with_curve)),
        f64::from(u8::from(result.sense_mismatch)), result.start_gap, result.end_gap,
        result.interval().min(), result.interval().max()]);
    Ok(())
}

fn code(result: solidcore::Result<solidcore::curve::step_edge::StepEdgeInterval>) -> f64 {
    match result {
        Err(SolidError::Unsupported { .. }) => 2.,
        Err(SolidError::InvalidInput { .. }) => 1.,
        _ => 0.,
    }
}

fn make_spline(degree: usize, controls: &[Vec3], knots: &[f64], mults: &[usize], weights: Option<&[f64]>)
    -> Result<Curve, SolidError>
{
    let form = if degree == 1 { BSplineCurveForm::PolylineForm } else { BSplineCurveForm::Unspecified };
    Ok(Curve::from(BSplineCurve::create_canonical(&CanonicalData {
        dim: 3, degree, control_points: controls, form, knot_multiplicities: mults, knots,
        knot_type: KnotType::Unspecified, weights, trim: None,
    })?))
}

fn p(x: f64, y: f64) -> Vec3 {
    Vec3::new(x, y, 0.)
}

fn pair(start: Vec3, end: Vec3) -> EdgeVertices {
    EdgeVertices::Pair { start, end }
}

fn print_row(name: &str, row: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in row {
        print!("\t{value:.17e}");
    }
    println!();
}
