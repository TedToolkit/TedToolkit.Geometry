// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the H28 straight pipe families and their cutter projections.

use serde_json::{Value, json};
use solidcore::threads::{Side, ThreadFailure, pipe::{Class, ClassLimits, Series, Size, Thread, american}};
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadRefusal, ThreadSide};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn limits(result: solidcore::Result<ClassLimits>) -> Value {
    match result {
        Ok(l) => {
            let d = l.limits;
            json!({"class": l.class.name(), "internal": l.side == Side::Internal, "allowance": l.allowance,
                "diameters": [d.major_min, d.major_max, d.pitch_min, d.pitch_max, d.minor_min, d.minor_max],
                "kept": l.kept_as_printed.iter().map(|v| json!([v.what, v.printed, v.value, v.construction, v.why])).collect::<Vec<_>>()})
        }
        Err(error) => match *error.thread_failure().unwrap() {
            ThreadFailure::NotFound { what } => json!({"notFound": what}),
            ThreadFailure::Invalid { why } => json!({"invalid": why}),
            ref other => panic!("unexpected straight pipe refusal {other:?}"),
        },
    }
}

fn main() {
    let classes = [Class::A2, Class::B2, Class::External, Class::Internal];
    for series in [Series::Npsm, Series::Npsl, Series::Npsc, Series::Npsf, Series::Npsi] {
        let rows = series.threads().into_iter().map(|thread| json!({"name": thread.designation(), "size": thread.size().in_sixteenths(),
            "tpi": thread.tpi(), "classes": thread.classes().iter().map(|c| c.name()).collect::<Vec<_>>(),
            "limits": classes.map(|class| limits(thread.limits(class))),
            "rule": classes.map(|class| limits(american::straight_limits_by_rule(series, thread.size(), class)))})).collect::<Vec<_>>();
        emit(series.name(), json!(rows));
    }

    for (key, series, size) in [("npsc-off-table-5", Series::Npsc, 80), ("npsc-off-table-6", Series::Npsc, 96),
        ("npsf-off-table-2", Series::Npsf, 32), ("npsi-off-table-15", Series::Npsi, 24),
        ("prediction-unknown-size", Series::Npsf, 10), ("prediction-unsupported-series", Series::Npsl, 8)] {
        let size = Size::sixteenths(size);
        emit(key, json!({"series": series.name(), "size": size.in_sixteenths(), "result": limits(american::straight_limits_by_rule(series, size, Class::Internal)),
            "catalogue": Thread::new(series, size).is_some()}));
    }

    for (key, designation) in [("npsm-half", "1-1/4-11 1/2 NPSM"), ("npsm-half-alt", "1 1/4-11.5NPSM"),
        ("npsc-joined", "1/8-27NPSC"), ("npsl-pitch-omitted", "2 NPSL"), ("npsi-dryseal", "1/8-27 DRYSEAL NPSI"),
        ("npsf-too-big", "2 NPSF"), ("npsl-wrong-tpi", "2-8 NPSL"), ("npsf-wrong-case", "1/2 npsf")] {
        emit(key, json!({"input": designation, "result": Thread::from_designation(designation).ok().map(|t| t.designation())}));
    }

    use ThreadSide::{External, Internal};
    for (key, designation, side, class) in [
        ("npsm-basic", "1/2 NPSM", External, None), ("npsm-2a", "1/2 NPSM", External, Some(("2A", External))),
        ("npsm-2b", "1/2 NPSM", Internal, Some(("2B", Internal))), ("npsl-external", "1/4 NPSL", External, Some(("external", External))),
        ("npsl-internal", "1/4 NPSL", Internal, Some(("internal", Internal))), ("npsc-internal", "1/2 NPSC", Internal, Some(("internal", Internal))),
        ("npsf-internal", "3/8 NPSF", Internal, Some(("internal", Internal))), ("npsi-internal", "1/2 NPSI", Internal, Some(("internal", Internal))),
        ("npsc-bad-class", "1/2 NPSC", External, Some(("external", External))), ("npsm-other-side", "1/2 NPSM", Internal, Some(("2A", External))),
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
