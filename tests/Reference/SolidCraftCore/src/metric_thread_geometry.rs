// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the pinned M and MJ basic thread geometry.

use serde_json::{Value, json};
use solidcore::threads::{ThreadFailure, metric::{self, Profile}};

fn main() {
    for (key, form, diameter, pitch) in [
        ("m-coarse", Profile::M, 10.0, 1.5),
        ("m-fine", Profile::M, 44.0, 1.0),
        ("m-off-list", Profile::M, 7.0, 0.9),
        ("mj", Profile::Mj, 10.0, 1.5),
        ("mj-fine", Profile::Mj, 6.0, 0.75),
        ("mj-limit", Profile::Mj, 10_000.0, 1.0),
        ("m-minor-zero", Profile::M, 1.226869, 1.0),
        ("mj-minor-zero", Profile::Mj, 1.154701, 1.0),
        ("diameters-collapse", Profile::M, 10.0, 1e-20),
        ("zero", Profile::M, 0.0, 0.2),
        ("too-large", Profile::Mj, 10_000.01, 1.0),
        ("pitch-too-large", Profile::Mj, 10_000.0, 10_000.01),
        ("nonfinite", Profile::M, 10.0, f64::INFINITY),
    ] {
        let record = match metric::basic(form, diameter, pitch) {
            Ok(value) => json!({
                "diameter": value.major, "pitch": value.pitch, "pitch_diameter": value.pitch_diameter,
                "minor_internal": value.minor_internal, "minor_external": value.minor_external,
                "root_radius": value.root_radius,
            }),
            Err(error) => refusal(*error.thread_failure().unwrap()),
        };
        println!("record\t{key}\t{record}");
    }
}

fn refusal(error: ThreadFailure) -> Value {
    match error {
        ThreadFailure::Invalid { why } => json!({"kind": "invalid", "detail": why}),
        ThreadFailure::NotFinite { what } => json!({"kind": "nonfinite", "parameter": what}),
        ThreadFailure::OutOfRange { what, value, above, up_to } =>
            json!({"kind": "out_of_range", "parameter": what, "value": value, "above": above, "up_to": up_to}),
        error => panic!("unexpected basic metric thread failure: {error:?}"),
    }
}
