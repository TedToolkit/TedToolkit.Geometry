// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the pinned ISO 965-1 tables and class limit assembly.

use serde_json::{Value, json};
use solidcore::threads::{Side, ThreadFailure, metric::{self, Class, Profile, iso965::{self, Position}}};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn refusal(error: solidcore::SolidError) -> Value {
    match *error.thread_failure().unwrap() {
        ThreadFailure::NotFinite { what } => json!({ "kind": "range", "what": what }),
        ThreadFailure::OutOfRange { what, .. } => json!({ "kind": "range", "what": what }),
        ThreadFailure::NotFound { what } => json!({ "kind": "missing", "what": what }),
        ThreadFailure::Invalid { why } => json!({ "kind": "invalid", "what": why }),
        error => panic!("unexpected metric thread failure: {error:?}"),
    }
}

fn class_result(profile: Profile, diameter: f64, pitch: f64, class: Class) -> Value {
    match metric::limits(profile, diameter, pitch, class) {
        Ok(row) => json!({
            "limits": row.limits.named().map(|(_, value)| value),
            "side": row.side.as_csv(),
            "deviation": row.deviation,
            "pitchTolerance": row.pitch_tolerance,
            "crestTolerance": row.crest_tolerance,
            "source": format!("{:?}", row.tolerances_from),
            "standing": row.provenance.map(|p| p.as_csv()),
            "restored": row.restored_misprint.map(|c| [c.on_the_reference_page, c.restored])
        }),
        Err(error) => refusal(error),
    }
}

fn main() {
    for q in iso965::PITCHES {
        let pitch = f64::from(q) / 100.0;
        let deviations = Position::ALL.map(|position| {
            let formula = iso965::rule_deviation(pitch, position);
            json!({
                "letter": position.letter(),
                "table": iso965::table_deviation(pitch, position),
                "formula": formula.map(|value| json!({"value": value})).unwrap_or_else(refusal),
            })
        });
        let crest = [Side::Internal, Side::External].map(|side|
            (3..=9).map(|grade| iso965::table_crest_tolerance(pitch, side, grade)).collect::<Vec<_>>()
        );
        emit(&format!("pitch-{q}"), json!({ "deviations": deviations, "crest": crest }));
    }

    for (lower, upper, _) in iso965::PITCH_TOLERANCE_ROWS {
        let rows: Vec<_> = iso965::PITCHES.into_iter().map(|q| {
            let sides = [Side::Internal, Side::External].map(|side| {
                (3..=9).map(|grade| {
                    let range = (lower, upper);
                    iso965::row_pitch_tolerance(range, q, side, grade).map(|value| json!({
                        "value": value,
                        "standing": iso965::pitch_tolerance_standing(range, q, side, grade).map(|p| p.as_csv()),
                        "restored": iso965::restored_cell(range, q, side, grade).map(|c| [c.on_the_reference_page, c.restored])
                    }))
                }).collect::<Vec<_>>()
            });
            json!({ "pitch": f64::from(q) / 100.0, "sides": sides })
        }).collect();
        emit(&format!("band-{upper}"), json!({ "lower": f64::from(lower) / 100.0, "upper": f64::from(upper) / 100.0, "rows": rows }));
    }

    let pitches = [0.31, 0.359, 0.506, 0.75 + 5e-10, 0.75 + 2e-9, 1.051, 8.01];
    let rules: Vec<_> = pitches.into_iter().flat_map(|pitch| {
        Position::ALL.map(|position| {
            let formula = iso965::rule_deviation(pitch, position);
            json!({
                "pitch": pitch,
                "letter": position.letter(),
                "table": iso965::table_deviation(pitch, position),
                "formula": formula.map(|value| json!({"value": value})).unwrap_or_else(refusal)
            })
        })
    }).collect();
    emit("off-table-deviations", json!(rules));

    for (key, profile, diameter, pitch, filter) in [
        ("m-standard", Profile::M, 10.0, 1.5, None),
        ("m-pooled-pitch", Profile::M, 4.0, 0.75, None),
        ("m-row-step-down", Profile::M, 4.0, 0.50, None),
        ("m-row-step-up", Profile::M, 240.0, 3.0, None),
        ("m-mixed-source", Profile::M, 10.0, 1.0 + 0.1, None),
        ("m-missing-pitch-band", Profile::M, 4.0, 1.25, None),
        ("m-blank-cell", Profile::M, 36.0, 1.0, Some("8H")),
        ("m-restored-external", Profile::M, 120.0, 8.0, Some("3h4h")),
        ("m-restored-internal", Profile::M, 240.0, 4.0, Some("8H")),
        ("mj-small", Profile::Mj, 4.0, 0.70, None),
        ("mj-large", Profile::Mj, 10.0, 1.50, None),
        ("mj-invalid-size", Profile::Mj, 1.0, 0.80, Some("4h6h")),
        ("last-bound", Profile::M, 355.0, 8.0, Some("8H")),
        ("out-of-range", Profile::M, 0.99, 0.50, Some("6H")),
        ("coarse-pitch", Profile::M, 1.5, 5.0, Some("6h")),
    ] {
        let classes: Vec<_> = Class::ALL.into_iter()
            .filter(|class| filter.is_none_or(|name| class.name() == name))
            .map(|class| json!({"class": class.name(), "result": class_result(profile, diameter, pitch, class)}))
            .collect();
        assert!(!classes.is_empty());
        emit(key, json!({ "form": profile.symbol(), "diameter": diameter, "pitch": pitch, "classes": classes }));
    }

    let spellings = ["6H", "6h", "4H5H", " 5g6g ", "6g6g", "3h4h", "9e8e", "4h6h", "5f", "6H6h", "06h", "６H", "8G8g", "  "];
    emit("class-spellings", json!(spellings.map(|text| [Some(text.to_owned()), Class::from_name(text).map(|class| class.name())])));
}
