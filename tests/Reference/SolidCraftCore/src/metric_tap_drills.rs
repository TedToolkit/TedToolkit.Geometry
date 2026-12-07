// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures metric drill selections, tolerance ranges and the 60-degree thread percentage.

use serde_json::{Value, json};
use solidcore::threads::{ThreadFailure, metric::Series, tap_drills};
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadSide};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn numeric(result: solidcore::Result<f64>) -> Value {
    match result {
        Ok(value) => json!({ "value": value }),
        Err(error) => match *error.thread_failure().unwrap() {
            ThreadFailure::Invalid { .. } => json!({ "parameter": null }),
            ThreadFailure::NotFinite { what } | ThreadFailure::OutOfRange { what, .. } => json!({ "parameter": what }),
            error => panic!("unexpected drill geometry refusal: {error:?}"),
        },
    }
}

fn main() {
    for (series, key, minimum_pitch, maximum_diameter) in [
        (Series::Coarse, "iso-coarse-table", 0, 5600),
        (Series::Fine, "iso-fine-table", 35, 5200),
    ] {
        let rows: Vec<_> = series.threads().into_iter()
            .filter(|thread| thread.diameter_hundredths() <= maximum_diameter && thread.pitch_hundredths() >= minimum_pitch)
            .map(|thread| {
                let drill = threads::default_drill(&thread.designation()).unwrap();
                json!({ "diameter": thread.diameter(), "pitch": thread.pitch(), "drill": drill.diameter_mm, "table": drill.from_table })
            })
            .collect();
        emit(key, json!(rows));
    }

    for (key, designation, form, diameter, pitch) in [
        ("m-unlisted", "M7x0.9", "M", 7.0, 0.9),
        ("m-unlisted-sub-hundredth", "M8x1.23456", "M", 8.0, 1.23456),
        ("m-fine-small", "M1x0.2", "M", 1.0, 0.2),
        ("m-coarse-outside", "M60", "M", 60.0, 5.5),
        ("m-fine-outside", "M55x4", "M", 55.0, 4.0),
        ("mj-default", "MJ6x1", "MJ", 6.0, 1.0),
        ("mj-unlisted", "MJ7x0.9", "MJ", 7.0, 0.9),
    ] {
        let drill = threads::default_drill(designation).unwrap();
        let range = threads::tap_drill_range(designation, None).unwrap();
        emit(key, json!({ "form": form, "diameter": diameter, "pitch": pitch, "drill": drill.diameter_mm, "table": drill.from_table, "range": range }));
    }

    for (key, designation, form, diameter, pitch, name) in [
        ("m-internal-range", "M8", "M", 8.0, 1.25, "6H"),
        ("m-special-class-range", "M8", "M", 8.0, 1.25, "5H6H"),
        ("m-unlisted-internal-range", "M7x0.9", "M", 7.0, 0.9, "6H"),
        ("mj-small-range", "MJ5x0.8", "MJ", 5.0, 0.8, "4H6H"),
        ("mj-large-range", "MJ6x1", "MJ", 6.0, 1.0, "4H5H"),
    ] {
        let class = ThreadClass { name: name.to_string(), side: ThreadSide::Internal };
        let range = threads::tap_drill_range(designation, Some(&class)).unwrap();
        emit(key, json!({ "form": form, "diameter": diameter, "pitch": pitch, "class": name, "range": range }));
    }

    let formula = [
        (8.0, 1.25), (6.0, 0.75), (10.0, 0.49), (10.0, 0.50), (10.0, 0.55), (10.0, 0.65),
        (8.0 + 5e-10, 1.25), (8.0 + 2e-9, 1.25), (8.0, 1.0001), (1.0, 2.0), (0.0, 0.5), (8.0, 0.0),
    ];
    emit("iso-formula", json!(formula.map(|(diameter, pitch)| json!({
        "diameter": diameter, "pitch": pitch, "result": numeric(tap_drills::iso_metric_drill(diameter, pitch))
    }))));
    let percent = [
        (8.0, 6.8, 1.25), (8.0, 8.0 - 1.299038 * 1.25, 1.25), (8.0, 8.0, 1.25),
        (8.0, 6.0, 1.25), (1.0, 0.5, 1.0), (8.0, 0.0, 1.25), (8.0, 7.9, 0.0),
    ];
    emit("percent", json!(percent.map(|(diameter, hole, pitch)| json!({
        "diameter": diameter, "hole": hole, "pitch": pitch, "result": numeric(tap_drills::percent_of_thread(diameter, hole, pitch))
    }))));
}
