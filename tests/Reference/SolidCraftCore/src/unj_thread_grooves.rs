// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the UNJ 60-degree profile with the controlled-root family geometry.

use serde_json::json;
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadRefusal, ThreadSide};

fn main() {
    use ThreadSide::{External, Internal};
    for (key, designation, series, diameter, tpi, side, class) in [
        ("basic-external", "0.2500-20 UNJC", "UNJC", 0.25, 20.0, External, None),
        ("basic-internal", "0.2500-20 UNJC", "UNJC", 0.25, 20.0, Internal, None),
        ("modelled-external", "0.2500-20 UNJC", "UNJC", 0.25, 20.0, External, Some(("3A", External))),
        ("modelled-internal", "0.2500-20 UNJC", "UNJC", 0.25, 20.0, Internal, Some(("3B", Internal))),
        ("unje-retained-minor", "0.3125-32 UNJEF", "UNJEF", 0.3125, 32.0, Internal, Some(("3B", Internal))),
        ("unjf-retained-minor", "0.3750-24 UNJF", "UNJF", 0.375, 24.0, Internal, Some(("3B", Internal))),
        ("unj-eight-retained-pitch", "1.7500-8 UNJ", "8UNJ", 1.75, 8.0, External, Some(("3A", External))),
        ("unj-twelve-retained-pitch", "0.9375-12 UNJ", "12UNJ", 0.9375, 12.0, External, Some(("3A", External))),
        ("unj-sixteen-retained-pitch", "2.1250-16 UNJ", "16UNJ", 2.125, 16.0, External, Some(("3A", External))),
        ("coarse-half-tpi", "2.0000-4.5 UNJC", "UNJC", 2.0, 4.5, External, Some(("3A", External))),
        ("wrong-side", "0.2500-20 UNJC", "UNJC", 0.25, 20.0, External, Some(("3B", Internal))),
        ("class-not-offered", "0.2500-20 UNJC", "UNJC", 0.25, 20.0, External, Some(("2A", External))),
        ("class-not-canonical", "0.2500-20 UNJC", "UNJC", 0.25, 20.0, External, Some(("3a", External))),
        ("strict-eight-series-end", "4.1250-8 UNJ", "8UNJ", 4.125, 8.0, External, None),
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
            "designation": designation, "series": series, "diameter": diameter, "tpi": tpi,
            "internal": side == Internal, "class": class, "result": result
        }));
    }
}
