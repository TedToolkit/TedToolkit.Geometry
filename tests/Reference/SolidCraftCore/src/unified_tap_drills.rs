// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures Unified tap drills, probable holes, and the catalogue's default and range choices.

use serde_json::{Value, json};
use solidcore::threads::{ThreadFailure, catalogue, tap_drills::{self, Class, Drill, Of}, unified::{self, Series}};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn number(value: f64) -> String {
    format!("{:016x}", value.to_bits())
}

fn drill(row: Drill) -> Value {
    json!([
        row.class.name(), row.diameter, row.diameter_mm, row.fraction, row.percent_of_thread, row.probable_oversize,
        row.probable_hole, row.probable_hole_mm, row.percent_at_probable_hole, row.not_in_iso_r_235,
        row.editions.map(|editions| [editions.in_1969(), editions.in_1991()]),
        row.kept_as_printed.into_iter().map(|cell| json!([format!("{:?}", cell.quantity), cell.printed, cell.rule])).collect::<Vec<_>>()
    ])
}

fn range(thread: catalogue::Thread, class: Option<unified::Class>) -> Value {
    let class = class.map(catalogue::Class::Unified);
    match thread.tap_drill_range(class.as_ref()) {
        Ok((min, max)) => json!([min, max]),
        Err(error) => json!(match *error.thread_failure().unwrap() {
            ThreadFailure::NotFound { .. } => "not-found",
            ThreadFailure::Invalid { .. } => "invalid",
            ref other => panic!("unexpected refusal: {other:?}"),
        }),
    }
}

fn main() {
    for series in Series::ALL {
        let records = series.threads().into_iter().map(|size| {
            let thread = catalogue::Thread::try_from(size).unwrap();
            let all = thread.tap_drill().unwrap();
            let selected = thread.default_drill().unwrap();
            let index = selected.drill.as_ref().map(|chosen| all.iter().position(|candidate| candidate == chosen).unwrap());
            let drills = all.into_iter().map(|row| drill(row.drill.unwrap())).collect::<Vec<_>>();
            json!({
                "designation": size.designation(), "drills": drills, "default": [json!(selected.diameter_mm), json!(index)],
                "range": range(thread, None),
                "internal_ranges": ([unified::Class::B1, unified::Class::B2, unified::Class::B3].map(|class| range(thread, Some(class)))),
            })
        }).collect::<Vec<_>>();
        emit(series.name(), json!(records));
    }

    let predicted = [(0.4375, 16.0), (0.5, 12.0), (0.5625, 16.0)].map(|(size, tpi)| {
        let row = unified::find(size, tpi).unwrap();
        let table = tap_drills::Thread::new(tap_drills::Series::Handbook, Of::Unified(row)).unwrap();
        let by_rule = table.drills_by_rule(Class::B3).unwrap().into_iter().map(drill).collect::<Vec<_>>();
        json!([row.designation(), by_rule])
    });
    emit("predicted", json!(predicted));

    let close_to_step = tap_drills::OVERSIZE_STEPS.iter().flat_map(|&(top, _)| {
        let inch = f64::from(top) / 10_000.0;
        [inch, inch + 0.5e-9, inch + 2e-9]
    });
    let extras = [0.0465 - 2e-9, 0.0465 - 0.5e-9, 0.0465, 0.04655, 0.05145, 0.06255, 1.0625, 20.0, 10_000.0];
    let holes = close_to_step.chain(extras).map(|diameter| {
        json!([number(diameter), tap_drills::probable_oversize(diameter).unwrap(), tap_drills::probable_hole(diameter).unwrap()])
    }).collect::<Vec<_>>();
    emit("holes", json!(holes));

    for (key, designation) in [
        ("custom-uns-integer", "1/4-21 UNS"),
        ("custom-uns-fractional", "1/4-21.25 UNS"),
        ("custom-uns-decimal", "0.4705-27.5 UNS"),
    ] {
        let thread = catalogue::read(designation).unwrap().thread;
        emit(key, json!({
            "default": thread.default_drill().unwrap().diameter_mm,
            "range": range(thread, None),
            "b2": range(thread, Some(unified::Class::B2)),
            "b1": range(thread, Some(unified::Class::B1)),
            "a2": range(thread, Some(unified::Class::A2)),
        }));
    }
}
