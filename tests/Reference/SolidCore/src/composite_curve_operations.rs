// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises SolidCore's composite_curve/p1.rs orientation, transform, editing and offset classification.

use std::error::Error;

use solidcore::{
    Kernel, Vec3,
    curve::{composite_curve::p1::{CompositeCurve, CompositeCurveSegment, curve_classify}, curve::Curve},
    geom::{axis2_placement::Axis2Placement, extent2d::Extent2d},
    nurbs::{b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
        b_spline_surface_n_lib::p2::OrientType},
    primitive::api_curves::create_analytic_circle,
};

pub fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let square = [Vec3::ZERO, Vec3::X, Vec3::new(1., 1., 0.), Vec3::Y];
    let curves = polyline(&square)?;
    orient(&kernel, "square", &curves, &[true; 4], Vec3::Z)?;
    let reversed = curves.iter().rev().cloned().collect::<Vec<_>>();
    orient(&kernel, "reversed-square", &reversed, &[false; 4], Vec3::Z)?;
    orient(&kernel, "opposite-normal", &curves, &[true; 4], -Vec3::Z)?;
    orient(&kernel, "edge-on", &curves, &[true; 4], Vec3::X)?;
    let near = Vec3::new(0., (1. - 4e-10_f64).sqrt(), 2e-5);
    orient(&kernel, "nearly-edge-on", &curves, &[true; 4], near)?;
    let tilted = square.map(|p| Vec3::new(8. + p.x, -3. + p.y, 5. + p.y));
    orient(&kernel, "tilted", &polyline(&tilted)?, &[true; 4], Vec3::new(0., -1., 1.).unitize()?)?;
    let bow_tie = [square[0], square[2], square[3], square[1]];
    orient(&kernel, "bow-tie", &polyline(&bow_tie)?, &[true; 4], Vec3::Z)?;
    let circle = Curve::from(create_analytic_circle(&kernel, Vec3::new(3., -2., 0.), 2.)?);
    orient(&kernel, "round-profile", &[circle], &[true], Vec3::Z)?;

    let first = line(Vec3::ZERO, Vec3::new(2., 0., 0.), 2., 4.)?;
    let second = line(Vec3::new(2., 2., 1.), Vec3::new(2., 0.1, 0.), 5., 6.)?;
    let mut curve = CompositeCurve::with_curves(3, vec![first, second], true, Some(&[true, false]), Some(&[0.1, 3.]))?;
    let mut placement = Axis2Placement::IDENTITY;
    placement.rotate_about_axis(std::f64::consts::FRAC_PI_2, Vec3::Z);
    placement.set_origin(Vec3::new(7., -4., 2.));
    curve.transform(&kernel, &placement, Some(Vec3::new(2., 3., 0.5)))?;
    emit_composite(&kernel, "transformed", &curve)?;
    let replacement = line(Vec3::new(2., 3., 0.), Vec3::new(2., 0., 0.), 8., 11.)?;
    curve.set_segment(1, CompositeCurveSegment::new(replacement, true, 0., 5.))?;
    emit_composite(&kernel, "replacement", &curve)?;

    let y = 4000.;
    let distance = 0.017;
    let original = line(Vec3::new(0., y, 0.), Vec3::new(2., y, 0.), 0., 1.)?;
    let offset = line(Vec3::new(0., y - distance, 0.), Vec3::new(2., y - distance, 0.), 0., 1.)?;
    let blocker = line(Vec3::new(0., y - 0.005, 0.), Vec3::new(2., y - 0.005, 0.), 0., 1.)?;
    print_row("offset-classification", [
        flag(curve_classify(&kernel, &offset, distance, 1e-5, &[&original], Some(&original))?),
        flag(curve_classify(&kernel, &offset, distance, 1e-5, &[&original, &blocker], Some(&original))?),
        (y - (y - distance)).abs(),
    ]);
    Ok(())
}

fn orient(kernel: &Kernel, key: &str, curves: &[Curve], senses: &[bool], normal: Vec3) -> Result<(), Box<dyn Error>> {
    let mut bounds = Extent2d::new();
    let orientation = CompositeCurve::compute_projected_loop_orientation(kernel, curves, senses, normal, Some(&mut bounds))?;
    let kind = match orientation {
        OrientType::Same => 1.,
        OrientType::Opposite => 2.,
        _ => 0.,
    };
    print_row(key, [kind, bounds.u_min(), bounds.v_min(), bounds.u_max(), bounds.v_max()]);
    Ok(())
}

fn emit_composite(kernel: &Kernel, name: &str, curve: &CompositeCurve) -> Result<(), Box<dyn Error>> {
    let domain = curve.natural_interval();
    let mut row = vec![domain.min(), domain.max(), flag(curve.is_closed())];
    let mut start = domain.min();
    for segment in curve.segments() {
        let range = segment.curve.natural_interval();
        let end = start + range.length();
        row.extend([start, end, range.min(), range.max(), flag(segment.same_sense)]);
        for f in [0., 0.4, 1.] {
            let t = range.evaluate(if segment.same_sense { f } else { 1. - f });
            let derivatives = segment.curve.evaluate(kernel, t, 1, false, false)?;
            let p = derivatives[0];
            let d = if segment.same_sense { derivatives[1] } else { -derivatives[1] };
            row.extend([p.x, p.y, p.z, d.x, d.y, d.z]);
        }
        start = end;
    }
    print_row(name, row);
    Ok(())
}

fn polyline(points: &[Vec3]) -> solidcore::Result<Vec<Curve>> {
    (0..points.len()).map(|i| line(points[i], points[(i + 1) % points.len()], 0., 1.)).collect()
}

fn line(a: Vec3, b: Vec3, lo: f64, hi: f64) -> solidcore::Result<Curve> {
    let spline = BSplineCurve::create_canonical(&CanonicalData {
        dim: 3, degree: 1, control_points: &[a, b], knots: &[lo, hi], knot_multiplicities: &[2, 2],
        weights: None, form: BSplineCurveForm::PolylineForm, knot_type: KnotType::Unspecified, trim: None,
    })?;
    Ok(Curve::from(spline))
}

fn flag(value: bool) -> f64 {
    f64::from(u8::from(value))
}

fn print_row(name: &str, row: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in row {
        print!("\t{value:.17e}");
    }
    println!();
}
