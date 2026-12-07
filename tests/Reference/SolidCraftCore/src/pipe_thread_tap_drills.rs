// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes ISO 2306 pipe drills and the catalogue's fallback and range rules.

use serde_json::{Value, json};
use solidcore::threads::{hose, pipe};
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadRefusal, ThreadSide};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn range(name: &str, class: Option<&ThreadClass>) -> Value {
    match threads::tap_drill_range(name, class) {
        Ok((minimum, maximum)) => json!([minimum, maximum]),
        Err(e) => json!({"refusal": match e {
            ThreadRefusal::NotFound { .. } => "NotFound",
            ThreadRefusal::ClassNotOffered { .. } => "ClassNotOffered",
            ThreadRefusal::Invalid { .. } => "Invalid",
            error => panic!("{name}: unexpected tap drill refusal {error:?}"),
        }}),
    }
}

fn observations(name: String, classes: &[(&str, ThreadSide)]) -> Value {
    json!({"name": name, "drills": threads::tap_drills(&name).unwrap(), "default": threads::default_drill(&name).unwrap(),
        "defaultRange": range(&name, None), "classes": classes.iter().map(|(c, side)| {
            let class = ThreadClass { name: (*c).to_string(), side: *side };
            json!({"class": class, "result": range(&name, Some(&class))})
        }).collect::<Vec<_>>()})
}

fn main() {
    use ThreadSide::{External, Internal};
    for (series, classes) in [
        (pipe::Series::G, &[("internal", Internal), ("A", External), ("B", External)][..]),
        (pipe::Series::R, &[("external", External), ("internal", Internal)]),
        (pipe::Series::Rc, &[("internal", Internal), ("external", External)]),
        (pipe::Series::Rp, &[("internal", Internal)]),
        (pipe::Series::Npt, &[("internal", Internal), ("external", External)]),
        (pipe::Series::Nptf, &[("internal", Internal), ("external", External)]),
        (pipe::Series::Npsm, &[("2B", Internal), ("2A", External)]),
        (pipe::Series::Npsl, &[("internal", Internal), ("external", External)]),
    ] {
        emit(series.name(), json!(series.threads().into_iter().map(|t| observations(t.designation(), classes)).collect::<Vec<_>>()));
    }
    emit("NPSH", json!(hose::Series::Npsh.threads().into_iter().map(|t| {
        observations(t.designation(), &[("coupling", Internal), ("nipple", External)])
    }).collect::<Vec<_>>()));
}
