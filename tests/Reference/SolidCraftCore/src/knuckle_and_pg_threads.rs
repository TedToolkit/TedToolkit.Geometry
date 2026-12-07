// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the Rd and Pg sizes, source standing, basic dimensions and Ops boundary.

use serde_json::{Value, json};
use solidcore::threads::{ThreadFailure, knuckle::{self as rd, Standing}, pg};
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadRefusal, ThreadSide};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn standing(value: Standing) -> Value {
    json!({"sizes": format!("{:?}", value.sizes), "dimensions": value.dimensions.map(|b| format!("{b:?}")), "sources": value.sources})
}

fn rd_basic(result: solidcore::Result<rd::Basic>) -> Value {
    match result {
        Ok(b) => json!([b.major, b.pitch, b.tpi, b.pitch_diameter, b.root_diameter_external, b.minor_diameter_internal, b.major_diameter_internal]),
        Err(error) => match *error.thread_failure().unwrap() {
            ThreadFailure::OutOfRange { what, .. } | ThreadFailure::NotFinite { what } => json!({"range": what}),
            ThreadFailure::Invalid { why } => json!({"invalid": why}),
            ref error => panic!("unexpected Rd refusal {error:?}"),
        },
    }
}

fn cutter(name: &str, side: ThreadSide) -> Value {
    match threads::groove(name, side) {
        Ok(g) => {
            let (points, width) = threads::groove_section(&g, g.crest_r);
            json!({"groove": g, "section": points, "width": width})
        }
        Err(error) => json!({"refusal": match error {
            ThreadRefusal::NotFound { .. } => "NotFound",
            ThreadRefusal::Invalid { .. } => "Invalid",
            error => panic!("{name}: unexpected cutter refusal {error:?}"),
        }}),
    }
}

fn main() {
    let rows = rd::all_threads().into_iter().map(|t| {
        let name = t.designation();
        json!({"name": name, "diameter": t.diameter(), "tpi": t.tpi(), "series": t.series().name(),
            "basic": rd_basic(t.basic()), "classes": t.classes().len(), "standing": standing(t.standing()),
            "groove": cutter(&name, ThreadSide::External), "defaultDrill": threads::default_tap_drill(&name).ok()})
    }).collect::<Vec<_>>();
    emit("rd-catalogue", json!(rows));
    let rows = pg::Series::Pg.threads().into_iter().map(|t| {
        let name = t.designation();
        let b = t.basic().unwrap();
        json!({"name": name, "number": t.number_tenths(), "diameterTenths": t.diameter_tenths(), "classes": t.classes().len(),
            "basic": [b.major, b.pitch, f64::from(b.tpi), b.thread_depth, b.pitch_diameter, b.minor_diameter, b.radius, b.tap_drill],
            "standing": standing(t.standing()), "defaultDrill": threads::default_tap_drill(&name).unwrap(),
            "grooves": ([ThreadSide::External, ThreadSide::Internal].map(|side| cutter(&name, side)))})
    }).collect::<Vec<_>>();
    emit("pg-catalogue", json!(rows));

    for (key, name) in [("rd-case", "RD40X1/6"), ("rd-multiply", " r D 1 3 5 × 1 / 4 "), ("rd-diameter", "Rd 14"),
        ("rd-wrong-pitch", "Rd 40 x 1/8"), ("rd-outside", "Rd 13"), ("rd-not-reduced", "Rd 40 x 2/12"),
        ("rd-leading-zero", "Rd 040 x 1/006"), ("rd-leading-zeros-invalid", "Rd 0040")] {
        emit(key, json!({"name": name, "designation": rd::Thread::from_designation(name).ok().map(|t| t.designation())}));
    }
    for (key, name) in [("pg-number", "PG 13.5"), ("pg-comma", "p g 13,5"), ("pg-zero", "Pg 07.0"),
        ("pg-unlisted", "Pg 13"), ("pg-extra-decimal", "Pg 13.50"), ("pg-extra-digit", "Pg 007")] {
        emit(key, json!({"name": name, "designation": pg::Thread::from_designation(name).ok().map(|t| t.designation())}));
    }
    for (key, d, t) in [("rd-arbitrary", 30.25, 255), ("rd-minor-zero", 25.4, 1), ("rd-fine-after-root", 25.4_f64.next_up(), 1),
        ("rd-zero-tpi", 40.0, 0), ("rd-oversize", 1000.00001, 10)] {
        emit(key, json!({"diameter": d, "tpi": t, "basic": rd_basic(rd::basic(d, t))}));
    }
}
