// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the catalogue, H28 fit rules and portable groove output for BSW, BSF and BA.

use serde_json::{Value, json};
use solidcore::threads::{Side, ThreadFailure, whitworth::{self as wh, Basic, Class, ClassLimits, Series, Thread, TruncatedCrests}};
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadRefusal, ThreadSide};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn error(error: solidcore::SolidError) -> Value {
    match *error.thread_failure().unwrap() {
        ThreadFailure::NotFinite { what } | ThreadFailure::OutOfRange { what, .. } => json!({"range": what}),
        ThreadFailure::NotFound { what } => json!({"notFound": what}),
        ThreadFailure::Invalid { why } => json!({"invalid": why}),
        ref other => panic!("unexpected Whitworth refusal {other:?}"),
    }
}

fn basic(result: solidcore::Result<Basic>) -> Value {
    match result {
        Ok(b) => json!({"unit": format!("{:?}", b.unit), "values": [Some(b.major), Some(b.pitch), b.tpi, Some(b.depth), Some(b.pitch_diameter), Some(b.minor)],
            "kept": b.kept_as_stored.map(|v| json!([v.number, v.quantity, v.kept, v.rule, v.source]))}),
        Err(e) => error(e),
    }
}

fn crests(result: solidcore::Result<TruncatedCrests>) -> Value {
    match result {
        Ok(c) => json!({"values": [c.screw_major_max, c.screw_major_tolerance, c.nut_minor_min, c.nut_minor_tolerance, c.nut_minor_max],
            "source": format!("{:?}", c.provenance)}),
        Err(e) => error(e),
    }
}

fn limits(result: solidcore::Result<ClassLimits>) -> Value {
    match result {
        Ok(l) => {
            let d = l.limits;
            json!({"class": l.class.name(), "allowance": l.allowance, "tolerance": l.pitch_tolerance, "side": l.side == Side::Internal,
                "diameters": [d.major_min, d.major_max, d.pitch_min, d.pitch_max, d.minor_min, d.minor_max],
                "source": format!("{:?}", l.provenance), "misprint": l.misprint_not_followed.map(|v|
                    json!([v.series.name(), v.size, v.class.name(), v.quantity, v.printed, v.given, v.source]))})
        }
        Err(e) => error(e),
    }
}

fn main() {
    for series in [Series::Bsw, Series::Bsf, Series::Ba] {
        let rows = series.threads().into_iter().map(|t| {
            let name = t.designation();
            json!({"designation": name, "nominal": t.nominal(), "inchUnits": t.thirty_seconds(), "tpi": t.tpi(), "ba": t.ba_number(),
                "rulePitch": t.ba_number().map(|n| wh::ba_rule_pitch(n).unwrap()), "official": t.in_handbook_tables(), "discouraged": t.to_be_dispensed_with(),
                "classCount": t.classes().len(), "basic": basic(t.basic()), "limits": Class::ALL.map(|c| limits(t.limits_by_rule(c))),
                "crests": crests(t.american_truncated_crests()), "defaultDrill": threads::default_tap_drill(&name).ok()})
        }).collect::<Vec<_>>();
        emit(series.name(), json!(rows));
    }
    for (key, designation) in [
        ("spaced-bsw", "1 1/8 bsw"), ("tpi-bsw", "1-1/8-7 BSW"), ("inches-bsw", "1-1/8 in BSW"),
        ("quoted-bsf", "1/4\" BSF"), ("tie-low", "7/32 bsf"), ("tie-high", "9/32 BSF"),
        ("wrong-pitch", "1/4-26 BSW"), ("ba-prefix", "BA 2"), ("ba-suffix", "23ba"), ("ba-outside", "26 BA"),
        ("decimal-bsw", "0.25 BSW"), ("dispensed-with", "11/16 BSW"),
    ] {
        emit(key, json!({"input": designation, "designation": Thread::from_designation(designation).ok().map(|t| t.designation())}));
    }
    for (key, d, tpi) in [
        ("numeric-table", 0.25, 20.0), ("numeric-near-tie", 0.21875, 28.0), ("numeric-unlisted", 1.03125, 7.375),
        ("numeric-coarse", 0.13, 8.0), ("numeric-tiny", 0.0013, 1000.0), ("numeric-fine", 2.0, 150.0),
        ("numeric-unquantized", 0.25, 20.01), ("numeric-oversize", 1000.5, 20.0),
    ] {
        emit(key, json!({"diameter": d, "tpi": tpi, "basic": basic(wh::basic(d, tpi)),
            "crests": crests(wh::american_truncated_crests(d, tpi)), "limits": Class::ALL.map(|c| limits(wh::limits_by_rule(d, tpi, c)))}));
    }

    use ThreadSide::{External, Internal};
    for (key, designation, side, class) in [
        ("groove-bsw-screw", "1/4 BSW", External, None), ("groove-bsw-nut", "1/4 BSW", Internal, None),
        ("groove-fit-close", "1/4 BSW", External, Some(("close (class 3)", External))),
        ("groove-fit-medium", "1/4 BSF", Internal, Some(("medium (class 2)", Internal))),
        ("groove-fit-loose", "2-1/4 BSW", External, Some(("loose (class 1)", External))),
        ("groove-untabled-fit", "4 BSW", External, Some(("medium (class 2)", External))),
        ("groove-side-refusal", "1/4 BSW", Internal, Some(("close (class 3)", External))),
        ("groove-ba-small", "23 BA", External, None), ("groove-ba-hole", "2BA", Internal, None),
        ("groove-ba-class", "2 BA", Internal, Some(("close (class 3)", Internal))),
    ] {
        let class = class.map(|(name, side)| ThreadClass { name: name.to_string(), side });
        let result = match threads::modelled_groove(designation, side, class.as_ref()) {
            Ok(g) => {
                let (points, width) = threads::groove_section(&g, g.crest_r);
                json!({"groove": g, "section": points, "width": width})
            }
            Err(e) => json!({"refusal": match e {
                ThreadRefusal::NotFound { .. } => "NotFound",
                ThreadRefusal::ClassNotOffered { .. } => "ClassNotOffered",
                ThreadRefusal::Invalid { .. } => "Invalid",
                error => panic!("{designation}: unexpected cutter refusal {error:?}"),
            }}),
        };
        emit(key, json!({"designation": designation, "internal": side == Internal, "class": class, "result": result}));
    }
}
