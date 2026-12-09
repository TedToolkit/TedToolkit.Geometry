// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use serde_json::{Map, json};
use solidcore::curve::curve::{Curve, p1::test_span_accuracy};
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::{Kernel, Point3};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let controls = [
        Point3::ZERO,
        Point3::new(0.25, 0., 0.),
        Point3::new(0.5, 0., 0.),
        Point3::new(0.75, 0., 0.),
        Point3::new(1., 1e12, 0.),
    ];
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

    let start = 0.;
    let end = 0.0005;
    let first = source.evaluate(&k, start, 1, false, false)?;
    let last = source.evaluate(&k, end, 1, false, false)?;
    let mut observations = Map::new();
    for (key, fit_length) in [("natural-fit", 1.), ("clipped-fit", 0.001)] {
        let result = test_span_accuracy(
            &k, &source, fit_length, start, [first[0], first[1]], end, [last[0], last[1]], 1e-6, true,
        )?;
        if !result.max_dist.is_finite() {
            return Err(format!("{key} produced a non-finite distance").into());
        }
        observations.insert(key.to_owned(), json!([u8::from(result.passes), result.max_dist]));
    }
    println!("{}", json!({ "observations": observations }));
    Ok(())
}
