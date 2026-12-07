// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures exact metric cutting grooves and modelled class placements.

use serde_json::{Value, json};
use solidcore_ops::threads;
use solidcore_record::threads::{ThreadClass, ThreadRefusal, ThreadSide};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn main() {
    use ThreadSide::{External, Internal};
    for (key, designation, form, diameter, pitch, side, class) in [
        ("m-basic-external", "M8", "M", 8.0, 1.25, External, None),
        ("m-basic-internal", "M8", "M", 8.0, 1.25, Internal, None),
        ("m-modelled-external", "M8", "M", 8.0, 1.25, External, Some(("6g", External))),
        ("m-modelled-internal", "M8", "M", 8.0, 1.25, Internal, Some(("6H", Internal))),
        ("m-modelled-positive-deviation", "M10", "M", 10.0, 1.5, Internal, Some(("6G", Internal))),
        ("m-fine-unlisted", "M44x1", "M", 44.0, 1.0, External, Some(("6g", External))),
        ("m-off-table-internal", "M7x0.9", "M", 7.0, 0.9, Internal, Some(("6H", Internal))),
        ("m-restored", "M120x8", "M", 120.0, 8.0, External, Some(("3h4h", External))),
        ("mj-basic-external", "MJ6x1", "MJ", 6.0, 1.0, External, None),
        ("mj-basic-internal", "MJ6x1", "MJ", 6.0, 1.0, Internal, None),
        ("mj-modelled-external", "MJ6x1", "MJ", 6.0, 1.0, External, Some(("4h6h", External))),
        ("mj-modelled-small-internal", "MJ5x0.8", "MJ", 5.0, 0.8, Internal, Some(("4H6H", Internal))),
        ("mj-modelled-large-internal", "MJ6x1", "MJ", 6.0, 1.0, Internal, Some(("4H5H", Internal))),
        ("mj-class-not-offered", "MJ6x1", "MJ", 6.0, 1.0, Internal, Some(("4H6H", Internal))),
        ("m-wrong-side", "M8", "M", 8.0, 1.25, Internal, Some(("6g", External))),
        ("m-class-not-offered", "M8", "M", 8.0, 1.25, Internal, Some(("9H", Internal))),
        ("m-not-recommended-for-groove", "M8", "M", 8.0, 1.25, Internal, Some(("5H6H", Internal))),
        ("m-class-not-canonical", "M8", "M", 8.0, 1.25, External, Some(("6g6g", External))),
        ("m-invalid-shape", "M1x2", "M", 1.0, 2.0, External, None),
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
        emit(key, json!({ "form": form, "diameter": diameter, "pitch": pitch, "internal": side == Internal, "class": class, "result": result }));
    }
}
