// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Kernel, Point3};
use solidcore::curve::curve::{Curve, p1::test_span_accuracy};
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    for (key, height, end, tolerance, matched) in [
        ("all-samples", 1., 1., 0.1, true),
        ("second-fails", 1., 1., 0.05, true),
        ("first-fails", 1., 1., 0.01, true),
        ("dropped", 1., 1., 0.1, false),
        ("minimum-width", 1e12, 0.0005, 1e-6, true),
    ] {
        let controls = [Point3::ZERO, Point3::new(0.25, 0., 0.), Point3::new(0.5, 0., 0.),
            Point3::new(0.75, 0., 0.), Point3::new(1., height, 0.)];
        let source = Curve::from(BSplineCurve::create_canonical(&CanonicalData {
            dim: 3,
            degree: 4,
            control_points: &controls,
            form: BSplineCurveForm::Unspecified,
            knot_multiplicities: &[5, 5],
            knots: &[0., 1.],
            knot_type: KnotType::Unspecified,
            weights: None,
            trim: None,
        })?);
        let first = source.evaluate(&k, 0., 1, false, false)?;
        let last = source.evaluate(&k, end, 1, false, false)?;
        let result = test_span_accuracy(&k, &source, 0., [first[0], first[1]], end, [last[0], last[1]], tolerance, matched)?;
        println!("{key}\t{}\t{:.17e}", u8::from(result.passes), result.max_dist);
    }
    Ok(())
}
