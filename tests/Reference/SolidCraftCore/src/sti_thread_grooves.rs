// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the rounded-limit placement of tapped-hole cutter profiles for screw-thread inserts.

use serde_json::json;
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadRefusal, ThreadSide};

fn main() {
    use ThreadSide::{External, Internal};
    for (key, designation, side, class) in [
        ("inch-basic", "1/4-20 STI", Internal, None),
        ("metric-basic", "M8x1.25 STI", Internal, None),
        ("metric-fine", "M36x3 STI", Internal, None),
        ("inch-other", "13/16-16 STI", Internal, None),
        ("class-2b-retained-minimum", "1/4-20 STI", Internal, Some(("2B", Internal))),
        ("class-3b-retained-major", "1/4-20 STI", Internal, Some(("3B", Internal))),
        ("class-3b-numbered", "#8-36 STI", Internal, Some(("3B", Internal))),
        ("inactive-but-listed", "1-14 STI", Internal, Some(("3B", Internal))),
        ("metric-class-not-offered", "M8x1.25 STI", Internal, Some(("2B", Internal))),
        ("inch-class-not-offered", "1/4-20 STI", Internal, Some(("2A", External))),
        ("external-class-request", "1/4-20 STI", External, Some(("2B", Internal))),
        ("external-basic-counterpart", "1/4-20 STI", External, None),
        ("invalid-symbol", "M8x1.25 ST", Internal, None),
    ] {
        let class = class.map(|(name, side)| ThreadClass { name: name.to_string(), side });
        let result = match threads::modelled_groove(designation, side, class.as_ref()) {
            Ok(groove) => {
                let face_radius = groove.crest_r * if groove.internal { 0.997 } else { 1.003 };
                let (section, width) = threads::groove_section(&groove, face_radius);
                json!({
                    "crestDiameter": threads::modelled_crest_diameter(designation, side, class.as_ref()).unwrap(),
                    "groove": groove, "faceRadius": face_radius, "section": section, "width": width
                })
            }
            Err(error) => json!({ "refusal": match error {
                ThreadRefusal::ClassNotOffered { .. } => "ClassNotOffered",
                ThreadRefusal::Invalid { .. } => "Invalid",
                ThreadRefusal::NotFound { .. } => "NotFound",
                error => panic!("{key}: unexpected groove refusal {error:?}")
            }}),
        };
        println!("record\t{key}\t{}", json!({
            "designation": designation, "internal": side == Internal, "class": class, "result": result
        }));
    }
}
