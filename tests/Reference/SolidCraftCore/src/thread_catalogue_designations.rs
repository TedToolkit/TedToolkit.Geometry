// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes aggregate reading of the listed designations and tool callouts.

use serde_json::{Value, json};
use solidcore::threads::catalogue::{self, Misread, Reading};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn reading(r: Reading) -> Value {
    json!({
        "designation": r.thread.designation(), "item": format!("{:?}", r.thread.item()),
        "listed": r.thread.is_listed(), "starts": r.starts, "leftHand": r.left_hand, "class": r.class,
    })
}

fn main() {
    let all = catalogue::all();
    let exceptions = all.iter().filter_map(|&thread| {
        let designation = thread.designation();
        match catalogue::read(&designation) {
            Ok(r) if r.thread == thread && r.starts == 1 && !r.left_hand && r.class.is_none() => None,
            result => Some(json!([designation, result.ok().map(reading)])),
        }
    }).collect::<Vec<_>>();
    emit("canonical", json!({"count": all.len(), "exceptions": exceptions}));

    for (key, text) in [
        ("metric-listed", "M8x1.25"), ("metric-cased", " m8 × 1,25 "), ("mj-listed", "MJ1.6x0.35"),
        ("unified-listed", "1-1/8-7 UNC"), ("unified-cased", " 1/4-20 unc "), ("unj-listed", "1/4-28 UNJF"),
        ("iso-taper-alias", "bspt 1/2"), ("iso-parallel-alias", "bspp 1/2"), ("iso-internal-taper", "rc1/2"),
        ("iso-internal-parallel", "Rp3/4"), ("american-pipe-cased", "1/2-14npt"),
        ("american-pipe-nominal", "1 npt"), ("pipe-excluded", "1/2-14 NPSC"), ("pg-cased", "pg 13.5"),
        ("knuckle-cased", "rd 8 x 1/10"), ("acme-cased", "1/4-16 acme"), ("square-listed", "Sq 14x3"),
        ("acme-sanitary-excluded", "1.303-8 Acme form, sanitary fitting 1"),
        ("sti-marker", "1/4-20 STI"), ("sti-metric-marker", "M8x1.25 STI"),
        ("metric-left", "M8x1-LH"), ("acme-left", "1/4-16 ACME lh"), ("trapezoidal-left", "Tr 40x7LH"),
        ("metric-class", "M20 × 2 – 5H"), ("metric-invalid-class", "M8-5g-LH"), ("metric-repeat-class", "M8–6g6g"),
        ("metric-special", "M7x0.9"), ("metric-no-coarse-pitch", "M5.5"), ("metric-multistart", "M16xPh3P1.5"),
        ("metric-invalid-lead", "M16xPh4P1.5"), ("unified-class", "1/4-20 UNC-2A-LH"),
        ("unified-symbol-mismatch", "1/4-20 unf-2a lh"), ("unified-special", "1/4-21 UNC"),
        ("trapezoidal-special", "Tr 25x5"), ("trapezoidal-multistart", "Tr 40x14(P7)"),
        ("acme-class", "1/2-10 ACME-2G"), ("buttress-class", "2.5-8 BUTT-2A"), ("iso-pipe-class", "G1/2B"),
        ("custom", "Custom 10x1.5x60"), ("custom-invalid", "Custom 10x1.5x19"),
        ("zero-length", ""), ("wrong-symbol", "X 8"),
    ] {
        observe(key, text);
    }

    observe("max-designation-length", &format!("{}M8", " ".repeat(62)));
    observe("over-designation-length", &format!("{}M8", " ".repeat(63)));
}

fn observe(key: &str, text: &str) {
    let strict = match catalogue::read_as_written(text) {
        Ok(r) => json!(["Accepted", reading(r)]),
        Err(Misread::Refused(_)) => json!(["Refused"]),
        Err(Misread::NotAClass(class)) => json!(["NotAClass", class]),
        Err(Misread::RepeatedClass(class)) => json!(["RepeatedClass", class]),
        Err(Misread::SymbolMismatch { named, found }) => json!(["SymbolMismatch", format!("{named:?}"), found.designation()]),
    };
    emit(key, json!({"text": text, "read": catalogue::read(text).ok().map(reading), "written": strict}));
}
