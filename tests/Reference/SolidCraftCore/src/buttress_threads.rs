// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes both buttress catalogues, H28 limits, and the cutter seam used by Ops.

use serde_json::{Value, json};
use solidcore::threads::{Side, ThreadFailure, buttress::{self as bt, Basic, Class, ClassLimits, PrintedCell, Series, TableValue, Thread, Tolerances, Tpi, Wall}};
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadRefusal, ThreadSide};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn refusal(error: solidcore::SolidError) -> Value {
    match *error.thread_failure().unwrap() {
        ThreadFailure::NotFinite { what } | ThreadFailure::OutOfRange { what, .. } => json!({"range": what}),
        ThreadFailure::Invalid { why } => json!({"invalid": why}),
        ThreadFailure::NotFound { what } => json!({"notFound": what}),
        ref other => panic!("unexpected buttress refusal {other:?}"),
    }
}

fn basic(value: solidcore::Result<Basic>) -> Value {
    match value {
        Ok(b) => json!([b.major, b.pitch, b.pitch_diameter, b.minor_external, b.minor_internal, b.major_internal, b.thread_height]),
        Err(error) => refusal(error),
    }
}

fn size(t: Thread) -> Value {
    json!({"name": t.designation(), "inchUnits": t.ten_thousandths(), "major": t.major_diameter(),
        "pitchUm": t.metric_pitch().map(|p| p.um()), "tpiQuarters": t.tpi().map(|tpi| tpi.quarters()),
        "listed": t.in_series(), "nominal": t.nominal(), "basic": basic(t.basic())})
}

fn cell(c: &PrintedCell) -> Value {
    json!([c.class.name(), c.range, c.tpi_quarters, c.printed_units, c.formula_units(), c.printed, c.why])
}

fn source(source: TableValue) -> Value {
    match source {
        TableValue::Printed => json!({"kind": "Printed"}),
        TableValue::KeptAsPrinted(c) => json!({"kind": "KeptAsPrinted", "cell": cell(c)}),
        TableValue::NotPrinted { suggested } => json!({"kind": "NotPrinted", "suggested": suggested}),
        TableValue::MisprintNotFollowed(c) => json!({"kind": "MisprintNotFollowed", "cell": cell(c)}),
    }
}

fn tolerances(value: Tolerances) -> Value {
    json!({"class": value.class.name(), "range": value.range, "tpiQuarters": value.tpi.quarters(),
        "values": [value.pitch_diameter, value.crest, value.allowance], "pitchSource": source(value.pitch_diameter_from),
        "allowanceSource": source(value.allowance_from), "provenance": format!("{:?}", value.provenance())})
}

fn limits(value: solidcore::Result<ClassLimits>) -> Value {
    match value {
        Ok(l) => {
            let d = l.limits;
            json!({"diameters": [d.major_min, d.major_max, d.pitch_min, d.pitch_max, d.minor_min, d.minor_max],
                "kept": l.kept_as_printed().into_iter().map(cell).collect::<Vec<_>>(),
                "misprint": l.misprint_not_followed().map(cell), "tolerances": tolerances(l.tolerances)})
        }
        Err(error) => refusal(error),
    }
}

fn main() {
    for (key, series) in [("inch-plan", Series::Inch), ("metric-plan", Series::Metric)] {
        let rows = series.threads().into_iter().map(|t| {
            let class_limits = t.classes().iter().flat_map(|&c| [Side::External, Side::Internal].map(|s| limits(t.limits(c, s)))).collect::<Vec<_>>();
            json!([size(t), class_limits])
        }).collect::<Vec<_>>();
        emit(key, json!(rows));
    }
    for (range, bounds) in bt::RANGE_BOUNDS_SIXTEENTHS.windows(2).enumerate() {
        let diameter = (f64::from(bounds[0]) + f64::from(bounds[1])) / 32.0;
        let all_pitches = Tpi::ALL.map(|tpi| {
            let classes = Class::ALL.map(|c| json!({"printed": bt::is_printed(c, range, tpi),
                "formula": bt::formula_units(range, tpi, c), "tolerance": tolerances(bt::tolerances(diameter, tpi.value(), c).unwrap())}));
            json!({"quarters": tpi.quarters(), "increment": bt::pitch_increment(tpi), "suggested": bt::is_suggested(diameter, tpi), "classes": classes})
        });
        emit(&format!("range-{range}"), json!({"bounds": bounds, "diameter": diameter,
            "increment": bt::diameter_increment(range), "pitchRows": all_pitches}));
    }

    for (key, designation) in [
        ("fraction-hyphen", "1-1/8-16 BUTT"), ("fraction-spaces", "7-2 1/2 n butt"), ("decimal", "2.080-4 N BUTT"),
        ("push", "1/2-16 PUSH-BUTT"), ("pull", "2.080-4 PULL-BUTT"), ("quarter-tpi", "24-1.25 butt"),
        ("metric-spacing", " s 180 x 32 "), ("omitted-11", "S11x3"), ("held-out", "S195x18"), ("unknown-16", "S180x16"),
        ("off-list-tpi", "1/2-11 BUTT"), ("outside-size", "25-1 BUTT"), ("coarse-parse", "1/2-1 BUTT"),
        ("decimal-precision", "1.00000-12 BUTT"), ("hyphen-pitch", "7-2-1/2 BUTT"), ("fraction-eighth", "2 1/8-4 BUTT"),
    ] {
        let result = Thread::from_designation(designation).map(size).unwrap_or_else(refusal);
        emit(key, json!({"designation": designation, "result": result}));
    }

    for (key, diameter, tpi, wall) in [
        ("worked-example", 2.08, 4.0, Wall::Adequate), ("thin-wall", 2.08, 4.0, Wall::ThinTubing),
        ("coarse-both", 0.5, 2.5, Wall::Adequate), ("allowance-too-coarse", 0.535, 2.5, Wall::Adequate),
        ("range-below-slack", 0.5 - 5e-10, 20.0, Wall::Adequate), ("range-outside-slack", 24.0 + 2e-9, 1.0, Wall::Adequate),
        ("exact-preferred-tpi", 7.0, 2.4999, Wall::Adequate), ("finer-basic", 42.0, 1000.0, Wall::Adequate),
    ] {
        let class_limits = Class::ALL.iter().flat_map(|&c| [Side::External, Side::Internal].map(|s| limits(bt::limits_with(diameter, tpi, c, s, wall)))).collect::<Vec<_>>();
        emit(key, json!({"diameter": diameter, "tpi": tpi, "thin": wall == Wall::ThinTubing,
            "basic": basic(bt::inch_basic(diameter, tpi)), "limits": class_limits}));
    }
    for (key, diameter, pitch) in [("metric-arbitrary", 21.25, 2.5), ("metric-fine", 70.0, 1e-16), ("metric-coarse", 10.0, 7.0)] {
        emit(key, json!({"diameter": diameter, "pitch": pitch, "basic": basic(bt::metric_basic(diameter, pitch))}));
    }

    use ThreadSide::{External, Internal};
    for (key, designation, diameter, pitch, metric, side, class_name) in [
        ("groove-shaft", "2.080-4 BUTT", 2.08, 4.0, false, External, None),
        ("groove-hole", "2.080-4 BUTT", 2.08, 4.0, false, Internal, None),
        ("groove-class-1", "1-16 BUTT", 1.0, 16.0, false, External, Some("1")),
        ("groove-class-3", "1-16 BUTT", 1.0, 16.0, false, Internal, Some("3")),
        ("groove-metric-shaft", "S22x5", 22.0, 5.0, true, External, None),
        ("groove-metric-hole", "S22x5", 22.0, 5.0, true, Internal, None),
        ("groove-metric-special", "S21.25x2.5", 21.25, 2.5, true, Internal, None),
        ("groove-metric-no-class", "S22x5", 22.0, 5.0, true, Internal, Some("2")),
    ] {
        let class = class_name.map(|name| ThreadClass { name: name.to_string(), side });
        let result = match threads::modelled_groove(designation, side, class.as_ref()) {
            Ok(groove) => {
                let (section, width) = threads::groove_section(&groove, groove.crest_r);
                json!({"groove": groove, "section": section, "width": width})
            }
            Err(error) => json!({"refusal": match error {
                ThreadRefusal::ClassNotOffered { .. } => "ClassNotOffered",
                ThreadRefusal::NotFound { .. } => "NotFound",
                ThreadRefusal::Invalid { .. } => "Invalid",
                error => panic!("{key}: unexpected buttress groove refusal {error:?}"),
            }}),
        };
        emit(key, json!({"diameter": diameter, "pitch": pitch, "metric": metric, "class": class_name, "internal": side == Internal, "result": result}));
    }
}
