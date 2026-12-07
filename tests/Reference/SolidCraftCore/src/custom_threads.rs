// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the pinned custom screw-thread dimensions and designation contracts.

use serde_json::{Value, json};
use solidcore::threads::{ThreadFailure, custom::{self, Basic, Profile, Thread}};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn basic(value: Basic) -> Value {
    json!({
        "major": value.major,
        "pitch": value.pitch,
        "pitch_diameter": value.pitch_diameter,
        "minor_external": value.minor_external,
        "minor_internal": value.minor_internal,
        "major_internal": value.major_internal,
        "thread_height": value.thread_height,
        "crest_clearance": value.crest_clearance,
    })
}

fn observation(thread: Thread) -> Value {
    json!({
        "designation": thread.designation(),
        "token": thread.profile().token(),
        "flanks": thread.profile().flanks(),
        "basic": basic(thread.basic().unwrap()),
    })
}

fn refusal(error: solidcore::SolidError) -> Value {
    match *error.thread_failure().unwrap() {
        ThreadFailure::NotFinite { what } => json!({"kind": "Nonfinite", "parameter": what}),
        ThreadFailure::OutOfRange { what, value, above, up_to } =>
            json!({"kind": "OutOfRange", "parameter": what, "value": value, "above": above, "up_to": up_to}),
        ThreadFailure::Invalid { why } => json!({"kind": "Invalid", "detail": why}),
        ThreadFailure::NotFound { what } => json!({"kind": "NotFound", "detail": what}),
        ThreadFailure::Arithmetic { what } => json!({"kind": "Arithmetic", "parameter": what}),
    }
}

fn main() {
    for (key, designation) in [
        ("v60", "Custom 10x1.5x60"),
        ("v20", "Custom 30x1x20"),
        ("v90", "Custom 12x2x90"),
        ("v47", "   CUSTOM8,0000000 × 0,75 X 47,500000 "),
        ("tr15", "Custom Tr9x1.5"),
        ("tr175", "Custom Tr9x1.75"),
        ("tr5", "Custom Tr30x5"),
        ("tr55", "Custom Tr30x5.5"),
        ("tr12", "Custom Tr60x12"),
        ("tr13", "Custom tr 60x13"),
        ("acme-coarse", "Custom Acme30x4"),
        ("acme-exact", "Custom ACME30x2.54"),
        ("acme-fine", "Custom Acme12x2"),
        ("metric-buttress", "Custom S21x2.5"),
        ("inch-buttress", "custom butt30x2.5"),
        ("square", "Custom Square12x2"),
        ("limit", "Custom Square+10000x.5"),
    ] {
        emit(key, observation(Thread::from_designation(designation).unwrap()));
    }

    let angle = Profile::v(47.1234565).unwrap();
    emit("rounded", observation(Thread::of_mm(angle, 12.1234565, 1.1234565).unwrap()));
    emit("raw-basic", basic(custom::basic(angle, 12.123456789, 1.123456789).unwrap()));

    for (key, designation) in [
        ("unrecognized", "Tr20x2.5"),
        ("unknown-symbol", "Custom Xx20x2.5"),
        ("old-v-spelling", "Custom V60 10x1.5"),
        ("angle-range", "Custom 10x1.5x90.000001"),
        ("angle-precision", "Custom 10x1.5x60.0000001"),
        ("invalid-number", "Custom Tr1e1x1"),
        ("pitch-precision", "Custom Square10x0.1234567"),
        ("range-major", "Custom Square10000.000001x1"),
        ("range-pitch", "Custom Square10x11"),
        ("negative-pitch", "Custom Square10x-1"),
        ("zero-pitch", "Custom Square10x0"),
        ("no minor", "Custom S4x3"),
        ("too-coarse", "Custom 2x1x20"),
    ] {
        emit(key, refusal(Thread::from_designation(designation).unwrap_err()));
    }
    emit("too-long", refusal(Thread::from_designation(&format!("{}Custom Square12x2", " ".repeat(64))).unwrap_err()));
    emit("nonfinite-size", refusal(Thread::of_mm(Profile::Square, 10.0, f64::INFINITY).unwrap_err()));
    emit("nonfinite-angle", refusal(Profile::v(f64::NAN).unwrap_err()));
    emit("pitch-rounds-to-zero", refusal(Thread::of_mm(Profile::Square, 10.0, 1e-8).unwrap_err()));
    emit("raw-too-fine", refusal(custom::basic(Profile::Square, 10.0, 1e-17).unwrap_err()));
}
