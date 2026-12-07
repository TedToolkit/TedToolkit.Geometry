// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures STI inch and metric catalogue data and the MS33537E hole limits.

use serde_json::{Value, json};
use solidcore::threads::{Provenance, ThreadFailure, sti::{self, Class, ClassLimits, Options, Series, Thread}};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn bits(value: f64) -> String {
    format!("{:016x}", value.to_bits())
}

fn identity(thread: Thread) -> Value {
    json!([thread.series().name(), thread.designation()])
}

fn limits(result: solidcore::Result<ClassLimits>) -> Value {
    match result {
        Ok(row) => {
            let l = row.limits;
            json!({
                "values": [l.major_min, l.major_max, l.pitch_min, l.pitch_max, l.minor_min, l.minor_max],
                "tolerance": row.screw_pitch_tolerance, "deduction": row.amount_off, "minorTolerance": row.minor_tolerance,
                "printed": row.provenance == Provenance::SpecificationTable,
                "kept": row.kept_as_printed.iter().map(|cell| json!([format!("{:?}", cell.quantity), cell.value, cell.construction])).collect::<Vec<_>>(),
            })
        }
        Err(error) => match *error.thread_failure().unwrap() {
            ThreadFailure::NotFinite { what } | ThreadFailure::OutOfRange { what, .. } => json!({"range": what}),
            ThreadFailure::Invalid { why } => json!({"invalid": why}),
            ThreadFailure::NotFound { what } => json!({"notFound": what}),
            ref other => panic!("unexpected STI limit refusal: {other:?}"),
        },
    }
}

fn main() {
    for series in Series::ALL {
        let sizes = series.threads().into_iter().map(|thread| {
            let b = thread.basic().unwrap();
            json!({
                "nominal": thread.nominal(),
                "designation": thread.designation(),
                "basic": ([b.nominal, b.pitch, b.major, b.pitch_diameter, b.minor].map(bits)),
                "tpi": thread.tpi(),
                "inactive": thread.inactive_for_new_design(),
                "screw": thread.screw().map(|screw| screw.designation()),
                "classes": thread.classes().into_iter().map(|class| class.name()).collect::<Vec<_>>(),
                "limits": Class::ALL.map(|class| limits(thread.limits(class))),
            })
        }).collect::<Vec<_>>();
        emit(series.name(), json!({"inch": series.is_inch(), "sizes": sizes}));
    }

    let texts = ["1/4-20 STI", "1/4-20sti", "1-1/8-7 STI", "1 1/8-7 STI", "1-14 STI", "1/4-20", "#10-24 STI",
        "M8x1.25 STI", "M8  x 1.25  sti", "M8x1 STI", "M8×1 STI", "M8x1", "M8x1.2504 STI", "M8x1.251 STI",
        "M9x1.25 STI", "M4.5x0.75 STI", "#5-44 STI", "#12-28 STI", "1/4-18 STI", "1/4-20 STI-3B", ""];
    emit("designations", json!(texts.map(|text| json!([text, Thread::from_designation(text).ok().map(identity)]))));

    let inch = [(0.25, 20.0), (0.25, 20.00000001), (0.24995, 20.0), (0.25005, 20.0), (0.25005_f64.next_down(), 20.0),
        (1.0, 14.0), (0.8125, 16.0), (0.25, 28.0), (0.125, 44.0), (1.75, 5.0), (f64::NAN, 20.0)];
    let metric = [(2.0, 0.4), (8.0, 1.0), (8.0, 1.25), (8.00049, 1.25049), (8.0005, 1.2505), (8.00051, 1.2505),
        (4.5, 0.75), (9.0, 1.25), (27.0, 3.0), (39.0, 2.0), (39.0, 3.0), (f64::INFINITY, 1.0)];
    emit("inch-lookups", json!(inch.map(|(d,n)| json!([[bits(d), bits(n)], sti::find(d,n).ok().map(identity)]))));
    emit("metric-lookups", json!(metric.map(|(d,p)| json!([[bits(d), bits(p)], sti::find_metric(d,p).ok().map(identity)]))));

    for (key, diameter, tpi, class, as_printed) in [
        ("unlisted", 0.42, 29.25, Class::B2, true),
        ("series-match-window", 0.25001, 20.0, Class::B2, true),
        ("scaled-rounding-epsilon", 0.25002595_f64.next_down(), 20.0, Class::B2, false),
        ("limit-2b-12", 0.875, 12.0, Class::B2, false),
        ("limit-2b-7", 1.125, 7.0, Class::B2, false),
        ("fine-deduction-36", 0.138, 36.0, Class::B3, false),
        ("fine-deduction-36-below", 0.138, 36.0_f64.next_down(), Class::B3, false),
        ("fine-deduction-32", 0.138, 32.0, Class::B2, false),
        ("fine-deduction-32-below", 0.138, 32.0_f64.next_down(), Class::B2, false),
        ("nonpositive-2b-minor-tolerance", 2.0, 1.5, Class::B2, false),
        ("coarse-invalid-screw", 0.15, 4.0, Class::B2, false),
        ("fine-invalid-screw", 0.25, 700.0, Class::B3, false),
        ("nonfinite", 0.25, f64::INFINITY, Class::B2, true),
        ("formula-only", 0.25, 20.0, Class::B3, false),
    ] {
        emit(key, json!({
            "inputs": ([diameter,tpi].map(bits)), "class": class.name(), "asPrinted": as_printed,
            "limits": limits(sti::limits(diameter, tpi, class, Options { as_printed })),
        }));
    }
}
