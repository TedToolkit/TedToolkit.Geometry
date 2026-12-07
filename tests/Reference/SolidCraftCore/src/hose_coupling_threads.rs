// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes NH, NH(SPL) and NPSH geometry, handbook limits and portable projections.

use serde_json::{Value, json};
use solidcore::threads::{ThreadFailure, hose::{self, Basic, Class, ClassLimits, Series, Thread, Tolerances}, pipe::Size};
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

fn basic(b: Basic) -> Value {
    json!({"values": [b.tpi, b.pitch, b.height, b.major, b.pitch_diameter, b.minor], "hose": b.hose_size.in_sixteenths(),
        "allowance": b.allowance, "coupling": b.coupling_basic})
}

fn tolerances(t: Tolerances) -> Value {
    json!({"values": [t.allowance, t.pitch_diameter, t.major_nipple_minor_coupling, t.lead_deviation],
        "angle": [t.half_angle_deviation.degrees, t.half_angle_deviation.minutes]})
}

fn limit_record(l: ClassLimits) -> Value {
    let d = l.limits;
    json!({"class": l.class.name(), "provenance": format!("{:?}", l.provenance), "allowance": l.allowance, "pitchTolerance": l.pitch_tolerance,
        "diameters": [d.major_min, d.major_max, d.pitch_min, d.pitch_max, d.minor_min, d.minor_max],
        "kept": l.kept_as_printed.map(|k| [k.value, k.construction])})
}

fn main() {
    for series in Series::ALL {
        let rows = series.threads().into_iter().map(|t| json!({"name": t.designation(), "service": format!("{:?}", t.service()),
            "pipe": t.pipe_size().map(|p| p.in_sixteenths()), "threadsPerInchHalves": t.tpi_halves(),
            "basic": basic(t.basic().unwrap()), "classes": t.classes().into_iter().map(|c| c.name()).collect::<Vec<_>>(),
            "tolerances": t.tolerances().map(tolerances).unwrap_or_else(refusal),
            "limits": Class::ALL.map(|c| t.limits(c).map(limit_record).unwrap_or_else(refusal))})).collect::<Vec<_>>();
        emit(series.name(), json!(rows));
    }
    for (key, name) in [("garden-nh", "5/8-11 1/2NH"), ("chemical-nst", "3/4-8 NST"), ("navy-special", "4-6 NH (SPL)"),
        ("pipe-mixed", "1-1/4-11.5 npsh"), ("no-tpi", "1/2 NPSH"), ("over-max", "5-8 NPSH"),
        ("wrong-tpi", "1/2-8 NH"), ("nh-fire", "2 1/2-7 1/2NH"), ("nh-garden", "3/4--11-1/2NH")] {
        emit(key, json!({"input": name, "found": Thread::from_designation(name).ok().map(|t| t.designation())}));
    }

    for (key, d, tpi, allowance) in [("custom-nh", 3.25, 6.0, 0.021), ("custom-zero", 1.6, 9.0, 0.0),
        ("coarse", 0.1, 4.0, 0.0), ("bad-pitch", 2.0, 10.0, 0.01), ("negative-allowance", 2.0, 6.0, -0.1)] {
        emit(key, json!({"input": [d, tpi, allowance], "tolerances": hose::tolerances(tpi, allowance).map(tolerances).unwrap_or_else(refusal),
            "limits": Class::ALL.map(|class| hose::limits(d, tpi, allowance, class).map(limit_record).unwrap_or_else(refusal))}));
    }
    for (key, size, allowance) in [("custom-npsh-3", 48, 0.02), ("custom-npsh-6", 96, 0.025), ("custom-npsh-wrong-pitch", 4, 0.025), ("custom-npsh-absent", 10, 0.02)] {
        emit(key, json!({"size": size, "allowance": allowance,
            "limits": Class::ALL.map(|c| hose::npsh_limits(Size::sixteenths(size), allowance, c).map(limit_record).unwrap_or_else(refusal))}));
    }

    use ThreadSide::{External, Internal};
    for (key, name, side, class) in [("npsh-screw", "1/2-14 NPSH", External, None), ("npsh-hole", "1/2-14 NPSH", Internal, None),
        ("npsh-nipple", "1/2-14 NPSH", External, Some("nipple")), ("npsh-coupling", "1/2-14 NPSH", Internal, Some("coupling")),
        ("npsh-larger", "3-8 NPSH", External, None), ("npsh-larger-class", "3-8 NPSH", Internal, Some("coupling")),
        ("nh-not-aggregate", "3/4-8NH", External, None)] {
        let class = class.map(|label| ThreadClass { name: label.to_string(), side });
        let result = match threads::modelled_groove(name, side, class.as_ref()) {
            Ok(g) => {
                let (points, width) = threads::groove_section(&g, g.crest_r);
                json!({"groove": g, "section": points, "width": width})
            }
            Err(e) => json!({"refusal": match e {
                ThreadRefusal::NotFound { .. } => "NotFound",
                ThreadRefusal::ClassNotOffered { .. } => "ClassNotOffered",
                ThreadRefusal::Invalid { .. } => "Invalid",
                err => panic!("unexpected hose Ops refusal {err:?}"),
            }}),
        };
        emit(key, json!({"designation": name, "internal": side == Internal, "class": class, "result": result}));
    }
}
