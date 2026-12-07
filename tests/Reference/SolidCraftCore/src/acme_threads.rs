// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures Acme, Stub Acme and sanitary fitting profiles and class limits.

use serde_json::{Value, json};
use solidcore::threads::{Side, ThreadFailure, acme::{self, Basic, Class, ClassLimits, Series, Thread}};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn bits(value: f64) -> String {
    format!("{:016x}", value.to_bits())
}

fn identity(t: Thread) -> Value {
    json!([t.series().name(), t.ten_thousandths(), t.tpi_whole()])
}

fn refusal(error: solidcore::SolidError) -> Value {
    match *error.thread_failure().unwrap() {
        ThreadFailure::OutOfRange { what, .. } | ThreadFailure::NotFinite { what } => json!({"range": what}),
        ThreadFailure::Invalid { why } => json!({"invalid": why}),
        ThreadFailure::NotFound { what } => json!({"notFound": what}),
        ref other => panic!("unexpected Acme refusal: {other:?}"),
    }
}

fn basic(value: solidcore::Result<Basic>) -> Value {
    match value {
        Ok(v) => json!([v.major, v.pitch, v.height, v.pitch_diameter, v.minor].map(bits)),
        Err(error) => refusal(error),
    }
}

fn limits(value: solidcore::Result<ClassLimits>) -> Value {
    match value {
        Ok(row) => {
            let bounds = row.limits;
            json!({
                "class": row.class.name(), "side": format!("{:?}", row.side), "allowance": row.allowance,
                "pitchTolerance": row.pitch_tolerance, "basicMajor": row.basic_major,
                "limits": [bounds.major_min, bounds.major_max, bounds.pitch_min, bounds.pitch_max, bounds.minor_min, bounds.minor_max],
                "retained": row.kept_as_printed.iter().map(|cell| json!([format!("{:?}", cell.quantity), cell.value, cell.construction])).collect::<Vec<_>>(),
                "misprints": row.misprints_not_followed.iter().map(|cell| json!([format!("{:?}", cell.quantity), cell.printed, cell.construction])).collect::<Vec<_>>(),
            })
        }
        Err(error) => refusal(error),
    }
}

fn main() {
    for series in Series::ALL {
        let rows = series.threads().into_iter().map(|t| json!({
            "diameter": t.ten_thousandths(), "tpi": t.tpi_whole(), "nominal": t.nominal(), "fitting": t.fitting_size(),
            "designation": t.designation(), "basic": basic(t.basic()),
            "classes": t.classes().into_iter().map(|class| {
                json!([class.name(), limits(t.limits(class, Side::External)), limits(t.limits(class, Side::Internal))])
            }).collect::<Vec<_>>(),
        })).collect::<Vec<_>>();
        emit(series.name(), json!(rows));
    }
    emit("classes", json!(Class::ALL.map(|class| json!({
        "name": class.name(), "centralizing": class.is_centralizing(), "reduced": class.on_reduced_diameter(),
        "external": class.external_mates().iter().map(|mate| mate.name()).collect::<Vec<_>>(),
        "internal": class.internal_mates().iter().map(|mate| mate.name()).collect::<Vec<_>>(),
        "series": Series::ALL.map(|series| class.in_series(series)),
    }))));

    let texts = ["1/4-16 ACME", "1/2-10 stub acme", "1 1/8-5 ACME", "1-1/8-5 ACME", "1.125-5 Acme",
        "3/12-16 ACME", "+1.125-5 ACME", "1.12500-5 ACME", "1-1/8-5Acme", "1.462-8 Acme form, sanitary fitting 1",
        "1.462-8 sanitary fitting", "1.462-8 sanitary fitting 4", "1.994-8 sanitary fitting 1 1/2",
        "1.994-8 sanitary fitting 1-1/2", "1.994-8 sanitary fittings 1-1/2", "1/4-16 ACME-2G", "2-4 ACME", ""];
    emit("designations", json!(texts.map(|designation| json!([designation, Thread::from_designation(designation).ok().map(identity)]))));

    let pairs = [(0.25, 16.0), (0.2500001, 16.0), (0.25005, 16.0), (0.25005_f64.next_down(), 16.0),
        (0.25, 16.0000001), (0.5, 10.0), (1.462, 8.0), (1.46204, 8.0), (1.46206, 8.0),
        (5.0, 2.0), (f64::NAN, 8.0), (0.25, f64::INFINITY)];
    emit("lookups", json!(pairs.map(|(d, n)| json!({
        "inputs": ([d, n].map(bits)),
        "found": acme::find(d, n).ok().map(identity),
        "series": Series::ALL.map(|series| acme::find_in(series, d, n).ok().map(identity)),
    }))));

    use Class::*;
    use Series::*;
    use Side::*;
    for (key, series, d, n, class, side) in [
        ("g-off-table", GeneralPurpose, 1.31, 5.5, G4, Internal),
        ("stub-clearance-threshold", Stub, 0.7, 10.0, G2, External),
        ("stub-clearance-fine-side", Stub, 0.7, 10.0_f64.next_up(), G2, External),
        ("centralizing-smallest", GeneralPurpose, 0.5, 10.0, C2, External),
        ("centralizing-below-range", GeneralPurpose, 0.4999, 10.0, C2, External),
        ("reduced-diameter", GeneralPurpose, 2.125, 4.0, C6, External),
        ("reduced-diameter-own-mate", GeneralPurpose, 2.125, 4.0, C5, Internal),
        ("sanitary-off-table", SanitaryFitting, 8.0, 8.5, Sanitary, Internal),
        ("wrong-class", Stub, 1.0, 5.0, G3, Internal),
        ("basic-domain-wider-than-limits", GeneralPurpose, 5.51, 4.0, G2, Internal),
        ("maximum-basic", GeneralPurpose, 100.0, 4.0, G2, Internal),
        ("coarse-invalid", GeneralPurpose, 0.074, 4.0, G2, External),
        ("too-fine-for-groove", Stub, 1.1, 100.0, G2, Internal),
        ("nonfinite", GeneralPurpose, f64::NAN, 6.0, G2, External),
    ] {
        emit(key, json!({
            "inputs": ([d, n].map(bits)), "series": series.name(), "class": class.name(), "side": format!("{side:?}"),
            "basic": basic(acme::basic(series, d, n)), "limits": limits(acme::limits(series, d, n, class, side)),
        }));
    }
}
