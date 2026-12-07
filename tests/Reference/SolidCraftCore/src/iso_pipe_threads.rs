// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes ISO 228-1 and ISO 7-1 basic dimensions, class limits and taper gauges.

use serde_json::{Value, json};
use solidcore::threads::{Side, ThreadFailure, pipe::{Basic, Class, ClassLimits, Series, Size, Taper, Thread, iso}};
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadRefusal, ThreadSide};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn refusal(error: solidcore::SolidError) -> Value {
    match *error.thread_failure().unwrap() {
        ThreadFailure::NotFound { what } => json!({"notFound": what}),
        ThreadFailure::Invalid { why } => json!({"invalid": why}),
        ref other => panic!("unexpected ISO pipe refusal {other:?}"),
    }
}

fn basic(b: iso::Basic) -> Value {
    json!({"tpi": b.tpi, "values": [b.pitch, b.pitch_exact, b.height, b.major, b.pitch_diameter, b.minor]})
}

fn limits(result: solidcore::Result<ClassLimits>) -> Value {
    match result {
        Ok(l) => {
            let d = l.limits;
            json!({"class": l.class.name(), "internal": l.side == Side::Internal, "tolerance": l.diametral_tolerance,
                "diameters": [d.major_min, d.major_max, d.pitch_min, d.pitch_max, d.minor_min, d.minor_max],
                "kept": l.kept_as_printed.iter().map(|value| format!("{value:?}")).collect::<Vec<_>>()})
        }
        Err(error) => refusal(error),
    }
}

fn gauge(result: solidcore::Result<Taper>) -> Value {
    match result {
        Ok(Taper::Iso(g)) => json!({"internal": g.side == Side::Internal, "diameters": basic(g.gauge_diameters),
            "toleranceQuarterTurns": g.tolerance.in_quarters(), "toleranceMm": g.tolerance_mm,
            "length": g.gauge_length.map(|l| [l.nominal, l.min, l.max]), "allowanceQuarterTurns": g.fitting_allowance.map(|turns| turns.in_quarters()),
            "allowanceMm": g.fitting_allowance_mm, "useful": g.useful_thread_min.map(|l| [l.at_nominal, l.at_shortest, l.at_longest]),
            "behindFace": g.gauge_plane_behind_face}),
        Ok(Taper::American(_)) => unreachable!(),
        Err(error) => refusal(error),
    }
}

fn main() {
    for series in [Series::G, Series::R, Series::Rc, Series::Rp] {
        let rows = series.threads().into_iter().map(|thread| {
            let Basic::Iso(b) = thread.basic().unwrap() else { unreachable!() };
            json!({"name": thread.designation(), "size": thread.size().in_sixteenths(), "basic": basic(b),
                "classes": thread.classes().into_iter().map(|class| class.name()).collect::<Vec<_>>(),
                "limits": ([Class::A, Class::B, Class::External, Class::Internal].map(|class| limits(thread.limits(class)))),
                "gauge": ([Class::External, Class::Internal].map(|class| gauge(thread.taper(class))))})
        }).collect::<Vec<_>>();
        emit(series.name(), json!(rows));
    }
    for (key, name) in [("g-no-space", "G1/2"), ("g-case", "g 1/2"), ("rc-case", "RC 1/4"), ("rp-spaces", " Rp  1  1/4 "),
        ("rp-hyphen", "Rp1-1/4"), ("g-unreduced", "G 2/4"), ("g-external-class-in-designation", "G 1/2 A"),
        ("r-g-only", "R 5/8"), ("g-only", "G 5/8"), ("g-max", "G 6"), ("g-unlisted", "G 7")] {
        emit(key, json!({"designation": name, "found": Thread::from_designation(name).ok().map(|t| t.designation())}));
    }
    for value in [0, 1, 8, 10, 96, 97] {
        let size = Size::sixteenths(value);
        emit(&format!("numeric-{value}"), json!({"size": value, "basic": iso::basic(size).map(basic).unwrap_or_else(refusal),
            "quarterTurns": iso::t2_turns(size).map(|v| json!(v.in_quarters())).unwrap_or_else(refusal)}));
    }
    use ThreadSide::{External, Internal};
    for (key, designation, side, fit) in [
        ("groove-g-basic-screw", "G 1/2", External, None), ("groove-g-basic-hole", "G 1/2", Internal, None),
        ("groove-g-class-a", "G 1/2", External, Some(("A", External))), ("groove-g-class-b", "G 3", External, Some(("B", External))),
        ("groove-g-class-internal", "G 1/16", Internal, Some(("internal", Internal))),
        ("groove-r", "R 1/2", External, None), ("groove-rc", "Rc 1/2", Internal, None),
        ("groove-rp", "Rp 1/2", Internal, Some(("internal", Internal))),
        ("groove-r-class", "R 1/2", External, Some(("external", External))),
        ("groove-r-wrong-side", "R 1/2", Internal, None), ("groove-rc-wrong-side", "Rc 1/2", External, None),
        ("groove-g-wrong-class-side", "G 1/2", Internal, Some(("A", External))),
    ] {
        let class = fit.map(|(name, side)| ThreadClass { name: name.to_string(), side });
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
