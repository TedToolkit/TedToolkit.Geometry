// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the checks and exact rounding shared by standard thread families.

use serde_json::{Value, json};
use solidcore::threads::{Limits, ThreadFailure, num};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn limits(rows: [Option<f64>; 6]) -> Limits {
    let [major_min, major_max, pitch_min, pitch_max, minor_min, minor_max] = rows;
    Limits { major_min, major_max, pitch_min, pitch_max, minor_min, minor_max }
}

fn main() {
    for (key, input) in [
        ("all", limits([Some(10.), Some(11.), Some(8.), Some(9.), Some(6.), Some(7.)])),
        ("pitch-only", limits([None, None, Some(8.), Some(9.), None, None])),
        ("missing-pitch", limits([Some(10.), None, None, None, None, Some(7.)])),
        ("single", limits([None, None, None, None, None, Some(7.)])),
        ("zero-width", limits([Some(10.), Some(10.), Some(8.), Some(8.), Some(6.), Some(6.)])),
        ("empty", Limits::default()),
        ("zero", limits([Some(0.), None, None, None, None, None])),
        ("nonfinite", limits([Some(f64::NAN), None, None, None, None, None])),
        ("inverted", limits([Some(10.), Some(9.), None, None, None, None])),
        ("adjacent-overlap", limits([Some(10.), None, None, Some(10.5), None, None])),
        ("adjacent-touch", limits([None, None, Some(8.), None, None, Some(8.)])),
        ("missing-pitch-touch", limits([Some(8.), None, None, None, None, Some(8.)])),
    ] {
        let refusal = input.checked_as_thread().err().map(|error| match *error.thread_failure().unwrap() {
            ThreadFailure::Invalid { why } => why,
            error => panic!("unexpected size-limit failure: {error:?}"),
        });
        emit(key, json!({"refusal": refusal}));
    }

    let inch = limits([None, Some(0.6234), Some(0.073), None, Some(0.000015), Some(0.000025)]);
    emit("inch-rows", json!(inch.to_mm_as_written().unwrap().named()));
    let nonfinite = limits([None, Some(f64::MAX), None, None, None, None]);
    emit("inch-out-of-range", json!(nonfinite.to_mm_as_written().is_err()));
    for (key, number, digits) in [
        ("round-2675", 2.675, 2),
        ("round-even-down", 2.5, 0),
        ("round-even-up", 3.5, 0),
        ("round-half-four", 0.03125, 4),
        ("round-below-four", 0.03125_f64.next_down(), 4),
        ("round-above-four", 0.03125_f64.next_up(), 4),
        ("negative-zero", -1e-200, 22),
        ("twenty-two-digits", 0.12345678901234567, 22),
        ("round-whole", 2.0_f64.powi(80), 22),
        ("round-over-precision", 1.25, 23),
        ("round-nonfinite", f64::INFINITY, 4),
    ] {
        emit(key, json!(num::py_round(number, digits).map(|x| format!("{:016x}", x.to_bits()))));
    }
}
