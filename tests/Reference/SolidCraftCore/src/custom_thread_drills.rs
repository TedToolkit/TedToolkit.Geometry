// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures portable drill sizing for custom thread geometry.

use serde_json::{Value, json};
use solidcore_ops::threads as ops;

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn main() {
    for (key, designation) in [
        ("v60", "Custom 10x1.5x60"),
        ("tr", "Custom Tr20x2.5"),
        ("acme", "Custom Acme30x4"),
        ("metric-buttress", "Custom S21x2.5"),
        ("inch-buttress", "Custom Butt30x2.5"),
        ("square", "Custom Square1.125x1"),
        ("rounds-down", "Custom Tr4.00049x2.5"),
        ("rounds-up", "Custom Tr4.00051x2.5"),
        ("half-thousandth", "Custom Square2.0005x1"),
    ] {
        emit(key, json!({
            "drill_diameter": ops::default_tap_drill(designation).unwrap(),
            "default": ops::default_drill(designation).unwrap(),
            "drills": ops::tap_drills(designation).unwrap(),
            "range": ops::tap_drill_range(designation, None).unwrap(),
        }));
    }
    let tiny = "Custom Square0.001001x0.001";
    emit("rounds-to-zero", serde_json::to_value(ops::default_drill(tiny).unwrap_err()).unwrap());
}
