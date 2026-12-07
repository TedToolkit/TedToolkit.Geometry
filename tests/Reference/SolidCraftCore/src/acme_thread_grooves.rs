// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures Acme-family basic and class-modelled cutter profiles.

use serde_json::json;
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadRefusal, ThreadSide};

fn main() {
    use ThreadSide::{External, Internal};
    for (key, designation, series, diameter, tpi, side, class) in [
        ("basic-external", "1/4-16 ACME", "Acme", 0.25, 16.0, External, None),
        ("basic-internal", "1/4-16 ACME", "Acme", 0.25, 16.0, Internal, None),
        ("general-external", "1/2-10 ACME", "Acme", 0.5, 10.0, External, Some("2G")),
        ("general-internal", "1/2-10 ACME", "Acme", 0.5, 10.0, Internal, Some("4G")),
        ("centralizing-low", "1/2-10 ACME", "Acme", 0.5, 10.0, External, Some("2C")),
        ("centralizing-retained-root", "3 1/2-2 ACME", "Acme", 3.5, 2.0, External, Some("5C")),
        ("centralizing-misprint", "5-2 ACME", "Acme", 5.0, 2.0, Internal, Some("6C")),
        ("stub-basic", "1/2-10 Stub ACME", "Stub Acme", 0.5, 10.0, Internal, None),
        ("stub-class", "5/8-8 Stub ACME", "Stub Acme", 0.625, 8.0, External, Some("2G")),
        ("sanitary-basic", "1.462-8 Acme form, sanitary fitting 1", "sanitary fitting", 1.462, 8.0, External, None),
        ("sanitary-class", "1.462-8 Acme form, sanitary fitting 1", "sanitary fitting", 1.462, 8.0, Internal, Some("sanitary")),
        ("unlisted-class", "1.3500-5 ACME", "Acme", 1.35, 5.0, Internal, Some("3C")),
        ("fractional-count", "1.3100-5.5 ACME", "Acme", 1.31, 5.5, External, None),
        ("wrong-class-family", "1/2-10 Stub ACME", "Stub Acme", 0.5, 10.0, Internal, Some("3G")),
        ("centralizing-below-half", "1/4-16 ACME", "Acme", 0.25, 16.0, Internal, Some("2C")),
        ("too-fine-for-flats", "1-150 ACME", "Acme", 1.0, 150.0, External, None),
    ] {
        let class = class.map(|name| ThreadClass { name: name.to_string(), side });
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
