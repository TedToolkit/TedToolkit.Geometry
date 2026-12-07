// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures ISO 2903 data, predictions, and whole-micrometre trapezoidal fit limits.

use serde_json::{Value, json};
use solidcore::threads::{Provenance, Side, ThreadFailure, trapezoidal::{self as tr, Band, Class, ClassLimits, KeptValue, Pitch, PitchTolerance, Position, TableValue}};
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadRefusal, ThreadSide};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn bits(value: f64) -> String {
    format!("{:016x}", value.to_bits())
}

fn refusal(error: solidcore::SolidError) -> Value {
    match *error.thread_failure().unwrap() {
        ThreadFailure::NotFinite { what } | ThreadFailure::OutOfRange { what, .. } => json!({"range": what}),
        ThreadFailure::Invalid { why } => json!({"invalid": why}),
        ThreadFailure::NotFound { what } => json!({"notFound": what}),
        ref other => panic!("unexpected trapezoidal refusal: {other:?}"),
    }
}

fn correction(row: &KeptValue) -> Value {
    json!([format!("{:?}", row.quantity), row.pitch_um, row.band.map(|band| format!("{band:?}")),
        row.value, row.rule, format!("{:?}", row.from)])
}

fn value(row: TableValue) -> Value {
    json!({"micrometres": row.value, "rule": row.rule, "kept": row.kept.map(correction)})
}

fn tolerance(result: solidcore::Result<PitchTolerance>) -> Value {
    match result {
        Ok(row) => json!({"tolerance": value(row.tolerance), "source": format!("{:?}", row.source)}),
        Err(error) => refusal(error),
    }
}

fn limits(result: solidcore::Result<ClassLimits>) -> Value {
    match result {
        Ok(row) => {
            let l = row.limits;
            json!({
                "class": row.class.name(),
                "diameters": [l.major_min, l.major_max, l.pitch_min, l.pitch_max, l.minor_min, l.minor_max],
                "deviation": row.deviation_um, "pitch": row.pitch_tolerance_um, "crest": row.crest_tolerance_um,
                "root": row.root_tolerance_um, "source": format!("{:?}", row.pitch_tolerance_from),
                "standard": row.provenance == Provenance::Standard,
                "kept": row.kept_as_printed.into_iter().map(correction).collect::<Vec<_>>(),
            })
        }
        Err(error) => refusal(error),
    }
}

fn main() {
    let basic = Pitch::ALL.map(|pitch| json!({
        "pitch": pitch.um(), "deviations": ([Position::H, Position::C, Position::E].map(|position| value(tr::deviation(position, pitch).unwrap()))),
        "boltMajor": value(tr::bolt_major_tolerance(pitch).unwrap()), "nutMinor": value(tr::nut_minor_tolerance(pitch).unwrap()),
    }));
    emit("crest-and-deviation", json!(basic));

    for band in Band::ALL {
        let (lower, upper) = band.limits();
        let d = (lower + upper) / 2.0;
        let cells = Pitch::ALL.map(|pitch| {
            let grades = [7, 8, 9].map(|grade| {
                let sides = [Side::External, Side::Internal].map(|side| json!([
                    tr::pitch_tolerance_by_rule(band, pitch, side, grade).unwrap(),
                    tolerance(tr::pitch_tolerance(d, pitch, side, grade)),
                ]));
                let bolt = [Position::C, Position::E].map(|position| json!([
                    tr::bolt_minor_tolerance_by_rule(band, pitch, position, grade).unwrap(),
                    tolerance(tr::bolt_minor_tolerance(d, pitch, position, grade)),
                ]));
                json!([grade, sides, bolt])
            });
            json!([pitch.um(), grades])
        });
        emit(&format!("{band:?}"), json!({"bounds": [lower, upper], "diameter": d, "pitches": cells}));
    }

    let rows = tr::Series::Tr.threads().into_iter().map(|size| {
        json!({
            "designation": size.designation(),
            "classes": size.classes().into_iter().map(|class| class.name()).collect::<Vec<_>>(),
            "limits": Class::ALL.map(|class| limits(size.limits(class))),
        })
    }).collect::<Vec<_>>();
    emit("catalogue-limits", json!(rows));

    let cases = [
        ("unlisted-whole-micron", 20.125, 4.0, Class::E7), ("unlisted-fractional-micron", 20.1255, 4.0, Class::E7),
        ("at-band-end", 45.0, 12.0, Class::C9), ("next-band", 45.001, 12.0, Class::C9),
        ("first-listed-bolt", 8.0, 1.5, Class::E7), ("below-class-range", 7.999, 1.5, Class::E7),
        ("missing-nut-cell", 240.0, 22.0, Class::H7), ("missing-nut-grade", 25.0, 7.0, Class::H8),
        ("pitch-not-in-series", 40.0, 7.5, Class::E7), ("pitch-close-to-series", 40.0, 7.0000000005, Class::E7),
        ("too-coarse", 8.0, 44.0, Class::E7), ("chart-kept", 85.0, 18.0, Class::E7),
        ("chart-nut-kept", 85.0, 18.0, Class::H7), ("chart-nut-iso-replacement", 200.0, 4.0, Class::H7),
        ("nonfinite", f64::NAN, 12.0, Class::E7), ("pitch-nonfinite", 22.0, f64::INFINITY, Class::E7),
    ];
    for (key, diameter, pitch, class) in cases {
        emit(key, json!({
            "input": ([diameter, pitch].map(bits)), "class": class.name(),
            "limits": limits(tr::limits(diameter, pitch, class)),
        }));
    }

    use ThreadSide::{External, Internal};
    for (key, designation, diameter, pitch, side, class_name, class_side) in [
        ("groove-nut-7h", "Tr 40x7", 40.0, 7.0, Internal, "7H", Internal),
        ("groove-bolt-7e", "Tr 40x7", 40.0, 7.0, External, "7e", External),
        ("groove-bolt-9c", "Tr 40x7", 40.0, 7.0, External, "9c", External),
        ("groove-unlisted", "Tr 22.125x4", 22.125, 4.0, External, "9c", External),
        ("groove-nut-iso-replacement", "Tr 200x4", 200.0, 4.0, Internal, "7H", Internal),
        ("groove-unavailable-nut-class", "Tr 40x7", 40.0, 7.0, Internal, "8H", Internal),
        ("groove-class-wrong-side", "Tr 40x7", 40.0, 7.0, External, "7H", Internal),
        ("groove-missing-nut-cell", "Tr 240x22", 240.0, 22.0, Internal, "7H", Internal),
        ("groove-class-wrong-case", "Tr 40x7", 40.0, 7.0, External, "7E", External),
    ] {
        let class = ThreadClass { name: class_name.to_string(), side: class_side };
        let result = match threads::modelled_groove(designation, side, Some(&class)) {
            Ok(groove) => {
                let face_radius = groove.crest_r * if groove.internal { 0.997 } else { 1.003 };
                let (section, width) = threads::groove_section(&groove, face_radius);
                json!({"groove": groove, "faceRadius": face_radius, "section": section, "width": width})
            }
            Err(error) => json!({"refusal": match error {
                ThreadRefusal::ClassNotOffered { .. } => "ClassNotOffered",
                ThreadRefusal::Invalid { .. } => "Invalid",
                ThreadRefusal::NotFound { .. } => "NotFound",
                error => panic!("{key}: unexpected trapezoidal groove refusal {error:?}"),
            }}),
        };
        emit(key, json!({"diameter": diameter, "pitch": pitch, "class": class_name, "internal": side == Internal, "result": result}));
    }
}
