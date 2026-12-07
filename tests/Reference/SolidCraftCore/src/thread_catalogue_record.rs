// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes portable catalogue records and strict reading at the Ops boundary.

use serde_json::{Value, json};
use solidcore::threads::catalogue::Item;
use solidcore_ops::threads;

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn result(input: &str) -> Value {
    match threads::find(input) {
        Ok(thread) => json!([input, thread, null]),
        Err(refusal) => json!([input, null, refusal]),
    }
}

fn main() {
    emit("items", json!(threads::items()));
    let representatives = Item::ALL.into_iter().filter_map(|item| item.threads().into_iter().next())
        .map(|t| result(&t.designation())).collect::<Vec<_>>();
    emit("representatives", json!(representatives));
    let callouts = ["M20 × 2 – 5H", "M8x1-6g-LH", "M16xPh3P1.5", "1/4-20 UNC-2A-LH", "RP3/4", "rc1/2",
        "G1/2B", "M7x0.9", "1/4-21 UNS", "Tr 25x5", "Tr 40x14(P7)", "3.59-6.75 ACME", "1-7 BUTT",
        "Custom 10x1.5x60", "Custom 10x1.5x42", "Custom Tr10x2", "Custom S10x2", "Custom Square10x2",
        "M8-5g", "M8-6g6g", "1/4-20 UNF", "no thread"];
    emit("callouts", json!(callouts.into_iter().map(result).collect::<Vec<_>>()));
}
