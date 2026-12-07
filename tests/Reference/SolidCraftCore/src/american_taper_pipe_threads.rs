// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the common American pipe dimensions and NPT/NPTF gauge and cutter rules.

use serde_json::{Value, json};
use solidcore::threads::{Side, ThreadFailure, pipe::{Basic, Class, Series, Size, Taper, Thread, american::{self as us, FormLimits}}};
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadRefusal, ThreadSide};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn refusal(error: solidcore::SolidError) -> Value {
    match *error.thread_failure().unwrap() {
        ThreadFailure::OutOfRange { what, .. } | ThreadFailure::NotFinite { what } => json!({"range": what}),
        ThreadFailure::NotFound { what } => json!({"notFound": what}),
        ThreadFailure::Invalid { why } => json!({"invalid": why}),
        ThreadFailure::Arithmetic { what } => json!({"arithmetic": what}),
    }
}

fn form(result: solidcore::Result<FormLimits>) -> Value {
    match result {
        Ok(f) => json!({"values": [f.taper_min, f.taper_max, f.thread_height_min, f.thread_height_max,
            f.crest_truncation_min, f.crest_truncation_max, f.root_truncation_min, f.root_truncation_max,
            f.crest_flat_min, f.crest_flat_max, f.root_flat_min, f.root_flat_max, f.lead_tolerance, f.angle_tolerance_deg],
            "angle": format!("{:?}", f.angle_on), "kept": f.kept_as_printed.map(|v| [v.value, v.construction])}),
        Err(error) => refusal(error),
    }
}

fn gauge(result: solidcore::Result<Taper>) -> Value {
    match result {
        Ok(Taper::American(g)) => json!({"internal": g.side == Side::Internal, "plane": format!("{:?}", g.gauged_at),
            "turns": g.tolerance_turns, "diameters": [g.pitch_basic, g.pitch_min, g.pitch_max], "taper": g.taper_basic_in_per_ft,
            "form": form(Ok(g.form))}),
        Ok(Taper::Iso(_)) => unreachable!(),
        Err(error) => refusal(error),
    }
}

fn basic(result: solidcore::Result<us::Basic>) -> Value {
    match result {
        Ok(b) => json!({"values": [b.outside_diameter, b.tpi, b.l1, b.e0, b.e1, b.e2, b.l2, b.height],
            "unrounded": ([b.e0_exact, b.e1_exact, b.e2_exact, b.l2_exact].map(|v| v.to_f64().unwrap()))}),
        Err(error) => refusal(error),
    }
}

fn main() {
    for series in [Series::Npt, Series::Nptf] {
        let rows = series.threads().into_iter().map(|t| {
            let Basic::American(b) = t.basic().unwrap() else { unreachable!() };
            json!({"name": t.designation(), "size": t.size().in_sixteenths(), "basic": basic(Ok(b)),
                "gauges": ([Class::External, Class::Internal].map(|c| gauge(t.taper(c))))})
        }).collect::<Vec<_>>();
        emit(series.name(), json!(rows));
    }

    for halves in [16, 23, 28, 36, 54, 32, 0] {
        emit(&format!("form-{halves}"), json!({"halves": halves, "npt": form(us::npt_form(halves)), "nptf": form(us::nptf_form(halves))}));
    }
    for (key, name) in [("half-pitch", "1-1/4-11 1/2 NPT"), ("half-pitch-hyphen", "1-1/4-11-1/2 NPT"),
        ("half-pitch-decimal", "1 1/4-11.5 NPT"), ("joined-series", "3/8-18NPT"), ("no-pitch", "1/2 NPT"),
        ("dryseal", "1/8-27 DRYSEAL NPTF"), ("wrong-pitch", "1/2-15 NPT"), ("wrong-case", "1/2 npt"),
        ("excluded-nptf", "8 NPTF"), ("unreduced", "2/4 NPT")] {
        emit(key, json!({"designation": name, "result": Thread::from_designation(name).ok().map(|t| t.designation())}));
    }
    for (key, d, tpi, l1) in [("custom", 1.12, 11.5, 0.4), ("custom-tie", 3.5, 8.0, 0.7),
        ("fine-tpi", 42.0, 1000.0, 0.75), ("coarse", 0.10, 3.0, 0.12), ("zero-length", 1.0, 18.0, 0.0),
        ("negative-diameter", -1.0, 16.0, 0.1)] {
        emit(key, json!({"input": [d, tpi, l1], "result": basic(us::taper_basic(d, tpi, l1))}));
    }
    for size in [0, 1, 2, 4, 48, 192, 193] {
        emit(&format!("nominal-{size}"), basic(us::npt_basic(Size::sixteenths(size))));
    }
    use ThreadSide::{External, Internal};
    for (key, designation, side, class) in [
        ("screw-npt", "1/2 NPT", External, None), ("hole-npt", "1/2 NPT", Internal, None),
        ("screw-nptf", "3/4 NPTF", External, None), ("hole-nptf", "1/8 NPTF", Internal, None),
        ("half-tpi-npt", "1-1/4 NPT", External, None), ("class-npt", "1/2 NPT", External, Some("external")),
        ("class-nptf", "1/2 NPTF", Internal, Some("internal")),
    ] {
        let class = class.map(|name| ThreadClass { name: name.to_string(), side });
        let result = match threads::modelled_groove(designation, side, class.as_ref()) {
            Ok(g) => {
                let (points, width) = threads::groove_section(&g, g.crest_r);
                json!({"groove": g, "section": points, "width": width})
            }
            Err(error) => json!({"refusal": match error {
                ThreadRefusal::NotFound { .. } => "NotFound",
                ThreadRefusal::ClassNotOffered { .. } => "ClassNotOffered",
                ThreadRefusal::Invalid { .. } => "Invalid",
                error => panic!("{designation}: unexpected cutter refusal {error:?}"),
            }}),
        };
        emit(key, json!({"designation": designation, "internal": side == Internal, "class": class, "result": result}));
    }
}
