// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Kernel, Point3, Result as SolidResult};
use solidcore::curve::curve::{Curve, p1::{SpanAccuracy, test_span_accuracy}};
use std::error::Error;

#[path = "../../SolidCore/src/hermite_span_accuracy_fixture.rs"]
mod fixture;

fn main() -> Result<(), Box<dyn Error>> {
    fixture::run()
}

fn span_accuracy(
    k: &Kernel,
    curve: &Curve,
    start: f64,
    first: [Point3; 2],
    end: f64,
    last: [Point3; 2],
    tolerance: f64,
    matched: bool,
) -> SolidResult<SpanAccuracy> {
    // The historical probe fit over the source curve's complete parameter interval.
    let fit_length = curve.natural_interval().length();
    test_span_accuracy(k, curve, fit_length, start, first, end, last, tolerance, matched)
}
