// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes aggregate tolerance classes and their standard-unit and written millimetre limits.

use serde_json::{Value, json};
use solidcore::threads::{Limits, Side, catalogue::{self, Class, Item, Thread}};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn class(c: Class) -> Value {
    json!([c.name(), format!("{:?}", c.side())])
}

fn six(limits: Limits) -> Value {
    json!(limits.named().map(|(_, value)| value))
}

fn thread_limits(t: Thread, c: Class) -> Option<Value> {
    let l = t.limits(c).ok()?;
    Some(json!([format!("{:?}", l.unit), six(l.limits), six(l.limits_mm), l.provenance.map(|p| p.as_csv())]))
}

fn classes_and_limits(t: Thread) -> Value {
    json!([t.designation(), t.classes().into_iter().map(|c| json!([class(c), thread_limits(t, c)])).collect::<Vec<_>>()])
}

fn main() {
    for item in Item::ALL {
        let threads = item.threads();
        let classes = threads.iter().map(|t| json!([t.designation(), t.classes().into_iter().map(class).collect::<Vec<_>>()])).collect::<Vec<_>>();
        let mut selected = Vec::new();
        if !threads.is_empty() {
            let mut indexes = vec![0, threads.len() / 2, threads.len() - 1];
            indexes.dedup();
            selected.extend(indexes.into_iter().map(|i| classes_and_limits(threads[i])));
        }
        emit(&format!("{item:?}"), json!({"classes": classes, "limits": selected}));
    }
    emit("BsptInternal", json!(Item::BsptR.threads_on(Side::Internal).into_iter().map(classes_and_limits).collect::<Vec<_>>()));

    for (key, designation) in [
        ("metric-special", "M7x0.9"), ("mj-special", "MJ7x0.9"), ("unified-special", "1/4-21 UNS"),
        ("trapezoidal-special", "Tr25x5"), ("buttress-metric-special", "S25x5"),
        ("buttress-inch-special", "1-7 BUTT"), ("acme-special", "1/2-6.25 ACME"),
        ("stub-acme-special", "1/2-6.25 Stub ACME"), ("custom-special", "Custom 10x1.5x60"),
    ] {
        emit(key, json!(catalogue::find(designation).ok().map(classes_and_limits)));
    }
    let t = catalogue::find("M8").unwrap();
    let class = solidcore::threads::metric::Class::from_name("5H6H").unwrap();
    emit("nonrecommended-metric", json!(thread_limits(t, Class::Metric(class))));
}
