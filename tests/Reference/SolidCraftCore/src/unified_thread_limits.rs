// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures Unified class calculations, construction data and printed exceptions from the pinned SolidCore.

use serde_json::{Value, json};
use solidcore::threads::{Provenance, ThreadFailure, unified::{self, Class, ClassLimits, Engagement, Options, Series}};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn bits(value: f64) -> String {
    format!("{:016x}", value.to_bits())
}

fn engagement(value: Engagement, diameter: f64, tpi: f64) -> Value {
    match value {
        Engagement::OneDiameter => json!(["one", bits(diameter), bits(diameter)]),
        Engagement::NinePitches { based_on } => json!(["nine", bits(9.0 / tpi), bits(based_on)]),
        Engagement::Given { length, based_on } => json!(["given", bits(length), bits(based_on)]),
    }
}

fn limits_result(result: &ClassLimits, diameter: f64, tpi: f64) -> Value {
    let limits = result.limits;
    json!({
        "class": result.class.name(),
        "side": format!("{:?}", result.side),
        "values": [
            result.allowance, Some(result.pitch_tolerance), limits.major_min, limits.major_max, limits.pitch_min,
            limits.pitch_max, limits.minor_min, limits.minor_max, result.minor_min_four_places, result.minor_max_four_places,
        ],
        "engagement": engagement(result.engagement, diameter, tpi),
        "handbook": result.provenance == Provenance::HandbookTable,
        "adjustments": result.kept_as_printed.iter()
            .map(|row| json!([row.quantity.name(), row.value, row.construction, row.printed_so])).collect::<Vec<_>>(),
        "misprint": result.misprint_not_followed.map(|row| json!([
            row.size, row.tpi, row.series.name(), row.class.name(), row.quantity.name(), row.printed
        ])),
    })
}

fn main() {
    for series in Series::ALL {
        let rows = series.threads().into_iter().map(|row| {
            let diameter = row.diameter_in();
            let tpi = row.tpi();
            json!({
                "designation": row.designation(),
                "tolerance_2a": unified::pitch_tolerance_2a(diameter, tpi, series).unwrap().to_string(),
                "engagement": engagement(unified::engagement(diameter, tpi, series).unwrap(), diameter, tpi),
                "classes": row.classes().into_iter().map(|class| {
                    limits_result(&row.limits(class).unwrap(), diameter, tpi)
                }).collect::<Vec<_>>(),
            })
        }).collect::<Vec<_>>();
        emit(series.name(), json!(rows));
    }

    let cases = [
        ("special-fits", 0.51, 19.5, Series::Uns, Class::A2, None, true),
        ("custom-nominal", 75.0, 21.0, Series::Uns, Class::B3, None, true),
        ("two-tenths-not-table", 0.62501, 11.0, Series::Unc, Class::A2, None, true),
        ("just-in-row", 0.6250000005, 11.0, Series::Unc, Class::A2, None, true),
        ("just-out-of-row", 0.6250000015, 11.0, Series::Unc, Class::A2, None, true),
        ("round-allowance-even", 0.625, 11.0, Series::Unc, Class::A1, None, false),
        ("round-pitch-tolerance-even", 0.8125, 16.0, Series::Un16, Class::A2, None, false),
        ("derived-pitch-tolerance", 2.1875, 16.0, Series::Uns, Class::A3, None, false),
        ("known-omission", 2.625, 4.0, Series::Un4, Class::B2, None, true),
        ("given-external", 0.625, 11.0, Series::Unc, Class::A2, Some(0.35), true),
        ("given-internal", 0.4375, 36.0, Series::Uns, Class::B3, Some(3.5), false),
        ("misprint-pitch", 6.0, 4.0, Series::Un4, Class::A2, None, false),
        ("misprint-matching-across-series", 0.4375, 36.0, Series::Unf, Class::A2, Some(0.42), true),
        ("three-place-below", 0.138 - 2e-9, 32.0, Series::Unf, Class::B2, None, false),
        ("three-place-tolerance", 0.138 - 0.5e-9, 32.0, Series::Unf, Class::B2, None, false),
        ("minor-formula-at-13", 0.6, 13.0, Series::Uns, Class::B3, None, false),
        ("minor-formula-below-13", 0.6, 13.0_f64.next_down(), Series::Uns, Class::B3, None, false),
        ("minor-formula-at-4", 0.6, 4.0, Series::Uns, Class::B1, None, false),
        ("minor-formula-below-4", 0.6, 4.0_f64.next_down(), Series::Uns, Class::B1, None, false),
        ("retained-allowance-is-too-large", 0.274, 4.5, Series::Unc, Class::A2, None, true),
        ("rounded-minors-cross", 0.25, 700.0, Series::Unc, Class::A2, None, true),
        ("rounded-diameter-bands-cross", 0.25, 370.0, Series::Unc, Class::A2, None, true),
        ("coarse-basic-profile", 0.2, 4.5, Series::Unc, Class::A2, None, true),
        ("engagement-zero", 0.25, 20.0, Series::Unc, Class::A2, Some(0.0), true),
        ("engagement-infinite", 0.25, 20.0, Series::Unc, Class::A2, Some(f64::INFINITY), true),
        ("engagement-largest", 0.25, 20.0, Series::Unc, Class::B2, Some(1000.0), true),
        ("engagement-denormal", 0.25, 20.0, Series::Unc, Class::B2, Some(f64::from_bits(1)), true),
        ("engagement-too-large", 0.25, 20.0, Series::Unc, Class::B2, Some(1000.0_f64.next_up()), true),
        ("diameter-largest", 1000.0, 6.0, Series::Unf, Class::B2, None, true),
        ("diameter-infinite", f64::INFINITY, 20.0, Series::Unc, Class::A2, None, true),
        ("tpi-infinite", 0.25, f64::INFINITY, Series::Unc, Class::B2, None, true),
    ];
    for (key, diameter, tpi, series, class, length_of_engagement, as_printed) in cases {
        let result = unified::limits(diameter, tpi, series, class, Options { length_of_engagement, as_printed });
        let observation = match result {
            Ok(limits) => limits_result(&limits, diameter, tpi),
            Err(error) => match *error.thread_failure().unwrap() {
                ThreadFailure::Invalid { why } => json!({"invalid": why}),
                ThreadFailure::NotFinite { what } | ThreadFailure::OutOfRange { what, .. } => json!({"range": what}),
                ref other => panic!("unexpected refusal for {key}: {other:?}"),
            },
        };
        emit(key, json!({
            "diameter": bits(diameter), "tpi": bits(tpi), "series": series.name(), "class": class.name(),
            "length": length_of_engagement.map(bits), "as_printed": as_printed, "result": observation,
        }));
    }

    let rows = unified::RANGES.iter().flat_map(|&(above, up_to, _)| {
        [above, above.next_up(), up_to, up_to + 0.5e-9, up_to + 2e-9]
    }).map(|diameter| {
        let tpi = 80.0;
        let series = Series::Uns;
        json!([
            bits(diameter), bits(tpi), engagement(unified::engagement(diameter, tpi, series).unwrap(), diameter, tpi),
            unified::pitch_tolerance_2a(diameter, tpi, series).unwrap().to_string(),
        ])
    }).collect::<Vec<_>>();
    emit("engagement-bands", json!(rows));
}
