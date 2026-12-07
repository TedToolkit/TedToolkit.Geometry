// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the uniform basic dimensions supplied by each catalogue family.

use serde_json::{Value, json};
use solidcore::threads::{Side, catalogue::{self, Dimensions, Item, Thread}};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn optional_dimensions(d: Dimensions) -> Value {
    json!([d.tpi, d.pitch_diameter, d.minor_internal, d.root_external, d.major_internal, d.thread_height,
        d.crest_clearance, d.root_radius.map(|r| r.0), d.root_radius.map(|r| r.1), d.crest_root_radius,
        d.pitch_diameter_at_small_end, d.effective_thread_length])
}

fn row(t: Thread) -> Value {
    let dimensions = t.dimensions().unwrap();
    let mm = t.dimensions_mm().unwrap();
    json!([t.designation(), format!("{:?}", dimensions.unit), [dimensions.major, dimensions.pitch],
        optional_dimensions(dimensions), [mm.major, mm.pitch], optional_dimensions(mm)])
}

fn main() {
    for item in Item::ALL {
        emit(&format!("{item:?}"), json!(item.threads().into_iter().map(row).collect::<Vec<_>>()));
    }
    emit("BsptInternal", json!(Item::BsptR.threads_on(Side::Internal).into_iter().map(row).collect::<Vec<_>>()));
    for (key, text) in [
        ("metric-special", "M7x0.9"), ("mj-special", "MJ7x0.9"), ("unified-special", "1/4-21 UNS"),
        ("trapezoidal-special", "Tr25x5"), ("buttress-metric-special", "S25x5"),
        ("buttress-inch-special", "1-7 BUTT"), ("acme-special", "1/2-6.25 ACME"),
        ("stub-acme-special", "1/2-6.25 Stub ACME"), ("custom", "Custom 10x1.5x60"),
        ("custom-trapezoidal", "Custom Tr10x2"),
    ] {
        let observed = catalogue::read(text).ok().map(|r| row(r.thread));
        emit(key, json!({"text": text, "dimensions": observed}));
    }
}
