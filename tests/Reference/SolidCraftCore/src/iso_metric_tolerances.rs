// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the pinned formula-based metric thread tolerances and R40 boundaries.

use serde_json::{Value, json};
use solidcore::threads::{Side, ThreadFailure, metric::iso965, num::{self, R40Tie}};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn tolerance(value: solidcore::Result<f64>) -> Value {
    match value {
        Ok(value) => json!({"value": value}),
        Err(error) => match *error.thread_failure().unwrap() {
            ThreadFailure::NotFinite { what } | ThreadFailure::OutOfRange { what, .. } => json!({"parameter": what}),
            ThreadFailure::NotFound { what } if what.starts_with("grade of that tolerance") => json!({"parameter": "grade"}),
            error => panic!("unexpected tolerance refusal: {error:?}"),
        },
    }
}

fn main() {
    for (key, pitch, side, grade) in [
        ("crest-external-min", 0.2, Side::External, 4),
        ("crest-external-8", 0.8, Side::External, 8),
        ("crest-external-max", 8.0, Side::External, 6),
        ("crest-internal-5", 0.25, Side::Internal, 5),
        ("crest-internal-8", 0.8, Side::Internal, 8),
        ("crest-internal-form-switch", 1.0, Side::Internal, 7),
        ("crest-internal-off-list", 0.431, Side::Internal, 4),
        ("crest-invalid-grade", 1.5, Side::External, 5),
        ("crest-below-grade-pitch", 0.299999998, Side::Internal, 6),
        ("crest-at-grade-pitch", 0.2999999995, Side::Internal, 6),
        ("crest-outside-pitch", 8.001, Side::External, 6),
    ] {
        emit(key, tolerance(iso965::rule_crest_tolerance(pitch, side, grade)));
    }
    for (key, diameter, pitch, side, grade) in [
        ("pitch-first-band", 1.4, 0.25, Side::External, 6),
        ("pitch-next-band", 1.4_f64.next_up(), 0.25, Side::External, 6),
        ("pitch-band-edge", 11.2, 1.5, Side::Internal, 6),
        ("pitch-last-band", 355.0, 8.0, Side::External, 9),
        ("pitch-internal-8-formula", 36.0, 1.0, Side::Internal, 8),
        ("pitch-external-low", 1.1, 0.2, Side::External, 3),
        ("pitch-outside-diameter", 0.99, 1.0, Side::External, 4),
        ("pitch-below-grade", 10.0, 0.34, Side::External, 7),
        ("pitch-nonfinite", 10.0, f64::NAN, Side::External, 4),
    ] {
        emit(key, tolerance(iso965::rule_pitch_tolerance(diameter, pitch, side, grade)));
    }
    let midpoint = 1.06_f64.sqrt();
    for (key, input) in [
        ("r40-decimal-boundary", 1e23),
        ("r40-lower-decade", 97.4),
        ("r40-upper-decade", 97.5),
        ("r40-small", 1.11e-200),
        ("r40-large", 1.11e200),
        ("r40-too-small", 2.23e-308),
        ("r40-too-large", 1e308),
        ("r40-below-midpoint", midpoint.next_down()),
        ("r40-at-midpoint", midpoint),
        ("r40-above-midpoint", midpoint.next_up()),
    ] {
        let larger = num::r40_step(input, R40Tie::Larger);
        let smaller = num::r40_step(input, R40Tie::Smaller);
        emit(key, json!({
            "up": larger, "down": smaller,
            "display": larger.and_then(num::r40_printed).map(|x| format!("{:016x}", x.to_bits())),
        }));
    }
}
