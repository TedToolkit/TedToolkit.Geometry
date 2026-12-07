// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the ISO 2902 plan shared by trapezoidal and square threads and their basic cuts.

use serde_json::{Value, json};
use solidcore::threads::{ThreadFailure, square, trapezoidal::{self, Basic, Pitch}};
use solidcore_ops::threads;
use solidcore_record::threads::ThreadSide;

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn bits(value: f64) -> String {
    format!("{:016x}", value.to_bits())
}

fn basic(value: solidcore::Result<Basic>) -> Value {
    match value {
        Ok(b) => json!([b.major, b.pitch, b.crest_clearance, b.pitch_diameter, b.minor_external, b.minor_internal, b.major_internal].map(bits)),
        Err(error) => match *error.thread_failure().unwrap() {
            ThreadFailure::NotFinite { what } | ThreadFailure::OutOfRange { what, .. } => json!({"range": what}),
            ThreadFailure::Invalid { why } => json!({"invalid": why}),
            ref other => panic!("unexpected trapezoidal refusal: {other:?}"),
        },
    }
}

fn groove(designation: &str, side: ThreadSide) -> Value {
    let groove = threads::groove(designation, side).unwrap();
    let face_radius = groove.crest_r * if groove.internal { 0.997 } else { 1.003 };
    let (section, width) = threads::groove_section(&groove, face_radius);
    json!({"groove": groove, "faceRadius": face_radius, "section": section, "width": width})
}

fn main() {
    emit("pitches", json!(Pitch::ALL.map(|pitch| json!([pitch.um(), pitch.label(), trapezoidal::crest_clearance_um(pitch)]))));
    let plan = trapezoidal::plan().into_iter().map(|line| json!({
        "diameter": line.diameter_mm,
        "columns": [Some(line.largest.um()), line.middle.map(Pitch::um), line.smallest.map(Pitch::um)],
        "preferred": line.preferred().um(),
        "sizes": line.pitches().into_iter().map(|pitch| {
            let thread = trapezoidal::Thread::new(line.diameter_mm, pitch).unwrap();
            json!([pitch.um(), thread.designation(), basic(thread.basic())])
        }).collect::<Vec<_>>(),
    })).collect::<Vec<_>>();
    emit("plan", json!(plan));

    let square = square::Series::Square.threads().into_iter().map(|size| {
        let b = size.basic().unwrap();
        json!({
            "diameter": b.major, "pitch": b.pitch, "depth": size.usual_depth_mm(),
            "designation": size.designation(), "basis": format!("{:?}", b.standing.sizes),
            "source": b.standing.sources, "classes": size.classes().len(),
        })
    }).collect::<Vec<_>>();
    emit("square", json!(square));

    let trapezoidal_names = ["Tr 40x7", " t R 4 0 × 7 ", "Tr 9x1,5", "Tr 9x1.50", "Tr 9x.15", "Tr 9x+1.5",
        "Tr 40x14(P7)", "Tr 40", "Tr 34x10", "Tr 9x1.500000000", "Tr 16x3", "Tr 300x44", "Tr 355x44", ""];
    emit("trapezoidal-designations", json!(trapezoidal_names.map(|name| json!([name, trapezoidal::Thread::from_designation(name).ok().map(|row| row.designation())]))));
    let square_names = ["Sq 22x5", "SQ 22", "S q 2 2 × 5", "Sq22x5.0", "Sq22x4", "Square 22", "Sq 38", "Sq 100x12",
        "Sq 101", "Sq0022x5", "Sq022x005", "Tr22x5", ""];
    emit("square-designations", json!(square_names.map(|name| json!([name, square::Thread::from_designation(name).ok().map(|row| row.designation())]))));

    let model_sizes = [(22.0, 5.0), (22.0000000005, 5.0000000005), (22.000000002, 5.0),
        (22.0, 5.000000002), (34.0, 6.0), (100.0, 12.0), (300.0, 44.0), (f64::NAN, 5.0), (22.0, f64::INFINITY)];
    emit("numeric", json!(model_sizes.map(|(d, p)| json!({
        "input": ([d, p].map(bits)),
        "trapezoidal": trapezoidal::find(d, p).ok().map(|row| row.designation()),
        "square": square::find(d, p).ok().map(|row| row.designation()),
    }))));

    let clearance = [0.0, f64::INFINITY, 1.5, 1.5_f64.next_up(), 1.75, 5.0, 5.0_f64.next_up(), 5.5, 12.0, 12.0_f64.next_up(), 13.0, 44.0];
    emit("clearance", json!(clearance.map(|pitch| json!([bits(pitch), trapezoidal::crest_clearance_mm(pitch)]))));
    for (key, d, microns) in [
        ("minor-zero", 1.8, 1500), ("minor-above-zero", 1.8_f64.next_up(), 1500), ("unlisted", 25.25, 7000),
        ("maximum-diameter", 355.0, 44000), ("diameter-above-maximum", 355.0_f64.next_up(), 44000), ("nonfinite", f64::NAN, 2000),
    ] {
        emit(key, json!({"diameter": bits(d), "pitch": microns, "basic": basic(trapezoidal::basic(d, Pitch::from_um(microns).unwrap()))}));
    }

    use ThreadSide::{External, Internal};
    for (key, designation, side) in [
        ("square-external", "Sq 22x5", External), ("square-internal", "Sq 100x12", Internal),
        ("tr-external", "Tr 40x7", External), ("tr-internal", "Tr 40x7", Internal), ("tr-special", "Tr 25.25x7", External),
    ] {
        emit(key, json!({"designation": designation, "internal": side == Internal, "result": groove(designation, side)}));
    }
}
