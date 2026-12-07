// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the portable catalogue drill tables and default selection.

use serde_json::json;
use solidcore_ops::threads;

fn main() {
    for (key, designation) in [
        ("metric-coarse", "M8"), ("metric-fine", "M8x1"), ("metric-minimum", "M1"), ("metric-off-list", "M7x0.9"),
        ("metric-off-table", "M68"), ("metric-precise", "M8.500001x1.000001"), ("mj", "MJ4x0.7"),
        ("unc-quarter", "1/4-20 UNC"), ("unf-half", "1/2-20 UNF"), ("unf-number", "#10-32 UNF"),
        ("unc-number", "#3-48 UNC"), ("unc-half", "1/2-13 UNC"), ("unc-seven-eighths", "7/8-16 UN"),
        ("unc-one-inch", "1-8 UNC"), ("unc-mixed-whole", "1 1/8-7 UNC"), ("unc-class3-no-hole", "9/16-16 UN"),
        ("unified-off-list", "1/4-21 UNS"), ("unj", "0.2500-28 UNJF"), ("sti", "1/4-20 STI"),
        ("g", "G 1/2"), ("r", "R 1/2"), ("rp", "Rp 2"), ("rc", "Rc 1/2"),
        ("npt", "1/2 NPT"), ("npsh", "1/2-14NPSH"), ("pg", "Pg 7"), ("knuckle", "Rd 40 x 1/6"),
        ("square", "Sq 22x5"), ("acme", "1/2-10 ACME"), ("custom", "Custom 10x1.5x60"),
        ("custom-trapezoidal", "Custom Tr10x2"), ("bad", "1/4-20 UNF"),
    ] {
        let rows = threads::tap_drills(designation).ok();
        let selected = threads::default_drill(designation).ok();
        println!("record\t{key}\t{}", json!({"designation": designation, "drills": rows, "default": selected}));
    }
}
