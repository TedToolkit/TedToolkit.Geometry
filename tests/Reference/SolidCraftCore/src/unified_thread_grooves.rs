// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures basic and class-modelled Unified groove and cutter sections.

use serde_json::{Value, json};
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadRefusal, ThreadSide};

fn main() {
    use ThreadSide::{External, Internal};
    let cases = [
        ("basic-external", "1/4-20 UNC", "UNC", 0.25, 20.0, External, None),
        ("basic-internal", "1/4-20 UNC", "UNC", 0.25, 20.0, Internal, None),
        ("numbered-unf", "#0-80 UNF", "UNF", 0.060, 80.0, Internal, Some(("2B", Internal))),
        ("unef", "1 3/16-18 UNEF", "UNEF", 1.1875, 18.0, External, Some(("2A", External))),
        ("half-tpi", "2-4 1/2 UNC", "UNC", 2.0, 4.5, Internal, Some(("1B", Internal))),
        ("constant-pitch", "1 3/16-12 UN", "12UN", 1.1875, 12.0, Internal, Some(("3B", Internal))),
        ("class-1a-allowance", "5/8-11 UNC", "UNC", 0.625, 11.0, External, Some(("1A", External))),
        ("class-2a-pitch", "13/16-16 UN", "16UN", 0.8125, 16.0, External, Some(("2A", External))),
        ("class-2b-minor", "#10-36 UNS", "UNS", 0.190, 36.0, Internal, Some(("2B", Internal))),
        ("class-3a-pitch-minimum", "2 3/16-16 UNS", "UNS", 2.1875, 16.0, External, Some(("3A", External))),
        ("round-open-root", "1/4-20 UNC", "UNC", 0.25, 20.0, Internal, Some(("3B", Internal))),
        ("decimal-special", "0.390-27 UNS", "UNS", 0.390, 27.0, External, Some(("3A", External))),
        ("unlisted-basic", "1/4-21.25 UNS", "UNS", 0.25, 21.25, External, None),
        ("unlisted-modelled", "1/4-21 UNS", "UNS", 0.25, 21.0, Internal, Some(("2B", Internal))),
        ("wrong-side", "1/4-20 UNC", "UNC", 0.25, 20.0, External, Some(("2B", Internal))),
        ("class-not-offered", "#10-24 UNC", "UNC", 0.190, 24.0, External, Some(("1A", External))),
        ("unlisted-class-not-offered", "1/4-21 UNS", "UNS", 0.25, 21.0, External, Some(("1A", External))),
        ("class-not-canonical", "1/4-20 UNC", "UNC", 0.25, 20.0, External, Some(("2a", External))),
        ("special-tpi-invalid", "1/4-1 UNS", "UNS", 0.25, 1.0, External, None),
    ];
    for (key, designation, series, diameter, tpi, side, class) in cases {
        let class = class.map(|(name, side)| ThreadClass { name: name.to_string(), side });
        let result: Value = match threads::modelled_groove(designation, side, class.as_ref()) {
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
