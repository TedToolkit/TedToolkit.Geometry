// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the UNJ catalogue, basic root dimensions and class limits from the pinned SolidCore.

use serde_json::{Value, json};
use solidcore::threads::{Provenance, ThreadFailure, unified::{self, Engagement, Spelling}, unj::{self, Class, Options, Series, Thread}};

fn number(value: f64) -> String {
    format!("{:016x}", value.to_bits())
}

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn identity(thread: Thread) -> Value {
    json!([thread.series().name(), thread.size().ten_thousandths(), thread.tpi_exact().halves()])
}

fn basic(diameter: f64, tpi: f64) -> Value {
    match unj::basic(diameter, tpi) {
        Ok(b) => json!([b.major, b.pitch, b.tpi, b.pitch_diameter, b.minor_internal, b.minor_external, b.root_radius_min, b.root_radius_max].map(number)),
        Err(error) => refusal(error),
    }
}

fn refusal(error: solidcore::SolidError) -> Value {
    match *error.thread_failure().unwrap() {
        ThreadFailure::NotFinite { what } | ThreadFailure::OutOfRange { what, .. } => json!({"range": what}),
        ThreadFailure::Invalid { why } => json!({"invalid": why}),
        ref other => panic!("unexpected UNJ refusal: {other:?}"),
    }
}

fn limits(diameter: f64, tpi: f64, series: unified::Series, class: Class, as_printed: bool) -> Value {
    match unj::limits(diameter, tpi, series, class, Options { as_printed }) {
        Ok(row) => {
            let l = row.limits;
            let engagement = match row.engagement {
                Engagement::OneDiameter => json!(["one", number(diameter), number(diameter)]),
                Engagement::NinePitches { based_on } => json!(["nine", number(9.0 / tpi), number(based_on)]),
                other => panic!("UNJ unexpectedly used custom engagement: {other:?}"),
            };
            json!({
                "values": [row.allowance, Some(row.pitch_tolerance), l.major_min, l.major_max, l.pitch_min, l.pitch_max,
                    l.minor_min, l.minor_max, row.root_radius_min, row.root_radius_max],
                "engagement": engagement,
                "as_printed": row.provenance == Provenance::SpecificationTable,
                "kept": row.kept_as_printed.iter().map(|cell| json!([cell.quantity.name(), cell.value, cell.construction])).collect::<Vec<_>>(),
                "misprints": row.misprints_not_followed.iter().map(|cell| json!([cell.quantity.name(), cell.printed, cell.construction])).collect::<Vec<_>>(),
            })
        }
        Err(error) => refusal(error),
    }
}

fn main() {
    for series in Series::ALL {
        let sizes = series.threads().into_iter().map(|thread| {
            let diameter = thread.diameter_in();
            let tpi = thread.tpi();
            json!({
                "size": thread.size().ten_thousandths(), "tpi": thread.tpi_exact().halves(),
                "nominal": thread.nominal(), "designation": thread.designation(),
                "spaced": thread.designation_fractional(Spelling::Spaced),
                "hyphenated": thread.designation_fractional(Spelling::Hyphenated),
                "basic": basic(diameter, tpi),
                "classes": Class::ALL.map(|class| limits(diameter, tpi, series.unified(), class, true)),
            })
        }).collect::<Vec<_>>();
        emit(series.name(), json!({"symbol": series.symbol(), "table": series.table(), "unified": series.unified().name(), "sizes": sizes}));
    }

    let designations = ["0.2500-20 UNJC", ".25-20 UNJC", "#10-24 unjc", "1/4-20UNJC", "1  1/8-7 UNJC",
        "1-1/8-7 UNJC", "2-4.5 UNJC", "2-4.50 UNJC", "2-4 1/2 UNJC", "2-4-1/2 UNJC", ".2500-20.0UNJC",
        "1.0625-8 UNJ", "1-1/16-8UNJ", "3.0000-8 UNJ", "4.0000-8 UNJ", "4.1250-8 UNJ",
        "1/4-32 UNJEF", "1/4-20 UNJF", "1/4-20 UNJC-3A", "1/4-20 UNC", "1/4-20 UNJ", "garbage", ""];
    emit("designations", json!(designations.map(|text| json!([text, Thread::from_designation(text).ok().map(identity)]))));

    let lookups = [(0.25, 20.0), (0.2500004, 20.0), (0.25005, 20.0), (0.25005_f64.next_up(), 20.0),
        (0.25, 19.99999999), (0.25, 32.0), (0.25, 28.0), (1.0625, 8.0), (4.0, 8.0), (4.125, 8.0),
        (1.0, 14.0), (0.39, 27.0), (f64::NAN, 20.0), (0.25, f64::INFINITY)];
    emit("lookups", json!(lookups.map(|(diameter, tpi)| json!({
        "inputs": ([diameter, tpi].map(number)),
        "found": unj::find(diameter, tpi).ok().map(identity),
        "series": Series::ALL.map(|series| unj::find_in(series, diameter, tpi).ok().map(identity)),
    }))));

    for (key, diameter, tpi, series, class, printed) in [
        ("off-list", 0.75, 21.25, unified::Series::Uns, Class::B3, true),
        ("outside-8unj", 4.125, 8.0, unified::Series::Un8, Class::A3, true),
        ("loose-table-lookup", 0.93751, 12.0, unified::Series::Un12, Class::A3, true),
        ("without-retained-minimum", 1.75, 8.0, unified::Series::Un8, Class::A3, false),
        ("different-tolerance-source", 1.75, 8.0, unified::Series::Uns, Class::A3, true),
        ("coarse-internal-at-12", 0.75, 12.0, unified::Series::Un12, Class::B3, false),
        ("fine-internal-just-over-12", 0.75, 12.0_f64.next_up(), unified::Series::Un12, Class::B3, false),
        ("basic-major-limit", 1000.0, 1000.0, unified::Series::Unc, Class::A3, false),
        ("strict-basic-root", 1.226869, 1.0, unified::Series::Uns, Class::A3, false),
        ("root-positive", 1.226869_f64.next_up(), 1.0, unified::Series::Uns, Class::A3, false),
        ("nonfinite", f64::NAN, 20.0, unified::Series::Unc, Class::B3, false),
        ("zero-tpi", 0.25, 0.0, unified::Series::Unc, Class::B3, false),
    ] {
        emit(key, json!({
            "inputs": ([diameter, tpi].map(number)), "series": series.name(), "class": class.name(),
            "printed": printed, "basic": basic(diameter, tpi), "limits": limits(diameter, tpi, series, class, printed),
        }));
    }
}
