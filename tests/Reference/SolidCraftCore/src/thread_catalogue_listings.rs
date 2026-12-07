// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes aggregate catalogue ordering, listed sizes, basic dimensions and side availability.

use serde_json::{Value, json};
use solidcore::threads::{Side, catalogue::{Item, Thread}};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn row(t: Thread) -> Value {
    let d = t.dimensions_mm().unwrap();
    json!([t.designation(), d.major, d.pitch, t.takes_side(Side::External), t.takes_side(Side::Internal)])
}

fn main() {
    for item in Item::ALL {
        let listed = item.threads().into_iter().map(row).collect::<Vec<_>>();
        emit(&format!("{item:?}"), json!(listed));
    }
    let paired = Item::BsptR.threads_on(Side::Internal).into_iter().map(row).collect::<Vec<_>>();
    emit("BsptInternal", json!(paired));
}
