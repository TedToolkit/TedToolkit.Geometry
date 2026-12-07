// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the catalogue's basic and class-modelled cutters at the portable Ops boundary.

use serde_json::{Value, json};
use solidcore::threads::catalogue::Item;
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadSide};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn case(designation: &str, side: ThreadSide, class: Option<&ThreadClass>) -> Value {
    let crest = threads::modelled_crest_diameter(designation, side, class).ok();
    let result = threads::modelled_groove(designation, side, class);
    match result {
        Ok(groove) => json!([designation, side, class, groove, crest, null]),
        Err(refusal) => json!([designation, side, class, null, crest, refusal]),
    }
}

fn main() {
    use ThreadSide::{External as Shaft, Internal as Hole};

    let basic = Item::ALL.into_iter().filter_map(|item| item.threads().into_iter().next())
        .flat_map(|t| [case(&t.designation(), Shaft, None), case(&t.designation(), Hole, None)])
        .collect::<Vec<_>>();
    emit("basic", json!(basic));

    let named = ["M8", "M8x1", "MJ4x0.7", "0.2500-28 UNJF", "1/4-20 UNC", "1/4-21 UNS", "1/4-20 STI", "1/2-10 ACME",
        "1/2-6.25 Stub ACME", "Tr 40x7", "2.5-8 BUTT", "3/8 BSW", "G1/2", "RP3/4", "Rc 1/2", "1/2 NPT", "1/2 NPTF",
        "1/2 NPSM", "1/2 NPSL", "1/2-14NPSH", "Custom 10x1.5x60"];
    let mut modelled = Vec::new();
    for designation in named {
        let record = threads::find(designation).unwrap();
        modelled.extend(record.classes.iter().map(|c| case(designation, c.side, Some(c))));
    }
    emit("modelled", json!(modelled));

    let extras = [
        case("1/4-20 UNC-2A-LH", Shaft, None), case("M8x1-6g", Hole, None), case("Rd 40 x 1/6", Shaft, None),
        case("Custom Tr10x2", Hole, None), case("Custom Square10x2", Shaft, None), case("Tr25x5", Shaft, None),
        case("3.59-6.75 ACME", Hole, None), case("1-7 BUTT", Shaft, None), case("1/4-20 UNF", Shaft, None),
        case("M8-6g6g", Shaft, None), case("no thread", Shaft, None),
        case("M8", Shaft, Some(&ThreadClass { name: "6H".into(), side: Hole })),
        case("M8", Hole, Some(&ThreadClass { name: "unknown".into(), side: Hole })),
    ];
    emit("cases", json!(extras));
}
