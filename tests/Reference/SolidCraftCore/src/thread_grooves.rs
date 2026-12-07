// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the pinned portable groove and cutting-section operations.

use serde_json::{Value, json};
use solidcore_ops::threads as ops;
use solidcore_record::threads::{ThreadGroove, ThreadSide};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn observed(groove: &ThreadGroove, face: f64) -> Value {
    let radius = (groove.crest_r + groove.root_r) / 2.0;
    json!({
        "groove": groove,
        "section": ops::groove_section(groove, face),
        "section_at_crest": ops::groove_section(groove, groove.crest_r),
        "width": ops::groove_width(groove, radius),
        "root_width": ops::groove_width(groove, groove.root_r),
        "extents": ops::groove_extents(groove, radius),
        "major_radius": ops::groove_major_r(groove),
        "start_major": ops::groove_start_major(groove),
        "reach": ops::groove_reach(groove),
        "at_major": ops::groove_at_major(groove, 2.0 * ops::groove_major_r(groove) + 0.75),
    })
}

fn main() {
    for (key, text) in [
        ("v60", "Custom 10x1.5x60"),
        ("v90", "Custom 12x2x90"),
        ("tr", "Custom Tr20x2.5"),
        ("acme", "Custom Acme30x4"),
        ("metric-buttress", "Custom S21x2.5"),
        ("inch-buttress", "Custom Butt30x2.5"),
        ("square", "Custom Square12x2"),
        ("tiny", "Custom Square1.125x1"),
    ] {
        for (suffix, side, by) in [("external", ThreadSide::External, 0.02), ("internal", ThreadSide::Internal, -0.02)] {
            let g = ops::groove(text, side).unwrap();
            emit(&format!("{key}-{suffix}"), observed(&g, g.crest_r + by));
        }
    }
    for (suffix, side, taper) in [("external", ThreadSide::External, 0.0625), ("internal", ThreadSide::Internal, -0.0625)] {
        let g = ThreadGroove { taper: Some(taper), gauge_length: Some(4.1), thread_length: Some(7.8),
            ..ops::groove("Custom S21x2.5", side).unwrap() };
        emit(&format!("tapered-{suffix}"), observed(&g, g.crest_r));
    }
    for (key, text) in [("too-fine-tr", "Custom Tr10x0.2"), ("too-fine-acme", "Custom Acme10x0.1"), ("invalid", "Custom 2x1x20")] {
        emit(key, serde_json::to_value(ops::groove(text, ThreadSide::External).unwrap_err()).unwrap());
    }
}
