// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures Unified inch thread catalogue and basic dimensions from the pinned SolidCore.

use serde_json::{Value, json};
use solidcore::threads::{ThreadFailure, unified::{self, Basic, Class, Series, Size, Spelling, Thread, Tpi}};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn dimensions(basic: Basic) -> Value {
    let values = [basic.major, basic.pitch, basic.tpi, basic.pitch_diameter, basic.minor_internal, basic.minor_external];
    json!(values.map(|value| format!("{:016x}", value.to_bits())))
}

fn identity(thread: Thread) -> Value {
    json!([thread.series().name(), thread.size().ten_thousandths(), thread.tpi_exact().halves()])
}

fn catalogue_row(thread: Thread) -> Value {
    json!({
        "size": thread.size().ten_thousandths(),
        "tpi": thread.tpi_exact().halves(),
        "designation": thread.designation(),
        "hyphenated": thread.designation_spelled(Spelling::Hyphenated),
        "classes": thread.classes().iter().map(|class| class.name()).collect::<Vec<_>>(),
        "printed": Class::ALL.map(|class| thread.printed_in(class)),
        "omitted": thread.omitted_from_table_2_21(),
        "basic": dimensions(thread.basic().unwrap()),
    })
}

fn main() {
    for series in Series::ALL {
        emit(series.name(), json!({
            "symbol": series.symbol(),
            "pitch": series.constant_pitch(),
            "table": series.table_pairs().iter().map(|(s, t)| [s.ten_thousandths(), t.halves()]).collect::<Vec<_>>(),
            "members": series.threads().into_iter().map(catalogue_row).collect::<Vec<_>>(),
        }));
    }
    emit("summary", json!({
        "threads": unified::all_threads().len(),
        "series": Series::ALL.map(|series| series.name()),
        "classes": Class::ALL.map(|class| json!([class.name(), format!("{:?}", class.side())])),
    }));

    let designations = [
        "1/4-20 UNC", " 1/4-20  unc\t", "1 1/8-7 UNC", "1-1/8-7 UNC", "1\n1/8-7 UNC", "1\u{a0}1/8-7 UNC",
        "2-4 1/2 UNC", "2-4-1/2 UNC", "#10-24 UNC", "#0-80 UNF", "#12-32 UNEF", "#12-28 UNF", "1-1/8-12 UN",
        "0.390-27 uns", "2-1/16-16 UNS", "1-14 UNS", "2 5/8-4 UN", "6-8 UN",
        "1/4-20 UN", "1-1/8-12 12UN", "0.3900-27 UNS", ".390-27 UNS", "2-4.5 UNC", "1  1/8 - 7 UNC",
        "1/4-20 UNC-2A", "0.390-27 UNſ", "0.390-27\u{2003}UNS", "", "garbage",
    ];
    emit("designations", json!(designations.map(|text| json!([text, Thread::from_designation(text).ok().map(identity)]))));

    let lookups: [(f64, f64); 24] = [
        (0.25, 20.0), (0.25, 28.0), (0.25, 32.0), (0.25, 27.0), (0.2500004, 20.0),
        (0.25005, 20.0), (0.25005_f64.next_down(), 20.0), (0.25005_f64.next_up(), 20.0),
        (0.24995, 20.0), (0.24995_f64.next_down(), 20.0), (0.24995_f64.next_up(), 20.0),
        (0.25, 19.9999999), (0.25, 20.0000001), (2.0, 4.5), (0.39, 27.0), (1.0, 14.0), (6.0, 8.0),
        (1000.0, 1000.0), (0.25, 0.0), (0.0, 20.0), (1000.01, 20.0), (0.25, 1000.01),
        (f64::NAN, 20.0), (0.25, f64::INFINITY),
    ];
    emit("lookups", json!(lookups.map(|(diameter, tpi)| {
        json!({
            "bits": ([diameter, tpi].map(|value| format!("{:016x}", value.to_bits()))),
            "found": unified::find(diameter, tpi).ok().map(identity),
            "by_series": Series::ALL.map(|series| unified::find_in(series, diameter, tpi).ok().map(identity)),
        })
    })));

    let labels = ["#0", "#12", "#+4", "#13", "#-1", " #08 ", "1 1/8", "1-1/8", "+1-1/8", "1  1/8", "1\t1/8",
        "6/16", "1/32", "2/4", "1/3", "4/4", "1/0", "-1/8", "0/16", "1 0/16", "0", "1", "+1", "1.",
        ".390", "0.39000", "0.39001", "0.0001", ".138", "1.2e1", "429496.7295", "429496.7296", "4294967296",
        "4294967295 1/16", "4294967296/16", "0.250000000000000000000000000000000000", "0.2500000000000000000000000000000000000",
        "429496.729500000000000000000000000000000000", "429496.72950000000000000000000000000000",
        "10\0", "++1", "+-1", "", ".",
    ];
    emit("nominal-labels", json!(labels.iter().map(|text| {
        json!([text, Size::parse(text).map(|size| json!([
            size.ten_thousandths(), size.number_size(), size.label(Spelling::Spaced), size.label(Spelling::Hyphenated)
        ]))])
    }).collect::<Vec<_>>()));
    emit("tpi-labels", json!([0u32, 1, 9, 40, 80_000, u32::MAX].map(|halves| {
        let tpi = Tpi::from_halves(halves);
        json!([tpi.halves(), tpi.value(), tpi.label(Spelling::Spaced), tpi.label(Spelling::Hyphenated)])
    })));
    emit("constructors", json!({
        "gauge": (0..=13u8).map(|number| Size::number(number).map(Size::ten_thousandths)).collect::<Vec<_>>(),
        "sixteenths": ([0, 11, u32::MAX / 625, u32::MAX / 625 + 1].map(|count| [json!(count), json!(Size::sixteenths(count).map(Size::ten_thousandths))])),
        "whole": ([0, 1, 40_000, u16::MAX].map(|count| [json!(count), json!(Tpi::whole(count).halves())])),
    }));

    for (key, diameter, tpi) in [
        ("basic-fractional-a", 0.25, 20.0), ("basic-fractional-b", 2.0, 4.5),
        ("basic-unlisted-count", 44.927, 11.313), ("basic-maximum", 1000.0, 1000.0),
        ("basic-not-finite", f64::NAN, f64::NEG_INFINITY), ("basic-infinite-count", 1.0, f64::INFINITY),
        ("basic-diameter-zero", 0.0, 12.0), ("basic-count-zero", 0.25, 0.0),
        ("basic-diameter-above-limit", 1000.0_f64.next_up(), 12.0), ("basic-count-above-limit", 0.25, 1000.0_f64.next_up()),
        ("basic-minor-at-zero", 1.226869, 1.0), ("basic-minor-above-zero", 1.226869_f64.next_up(), 1.0),
        ("basic-pitch-overflow", 1000.0, f64::from_bits(1)),
    ] {
        let result = match unified::basic(diameter, tpi) {
            Ok(basic) => json!({"dimensions": dimensions(basic)}),
            Err(error) => match *error.thread_failure().unwrap() {
                ThreadFailure::NotFinite { what } | ThreadFailure::OutOfRange { what, .. } => json!({"range": what}),
                ThreadFailure::Invalid { why } => json!({"invalid": why}),
                ref other => panic!("unexpected basic dimensions refusal: {other:?}"),
            },
        };
        emit(key, json!({
            "arguments": ([diameter, tpi].map(|value| format!("{:016x}", value.to_bits()))),
            "result": result
        }));
    }
}
