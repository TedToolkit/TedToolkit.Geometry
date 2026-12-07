// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the aggregate catalogue's numerical lookups in the standard unit and in millimetres.

use serde_json::{Value, json};
use solidcore::threads::catalogue::{Item, Pitch};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn main() {
    emit("maxima", json!(Item::ALL.map(|item| [json!(format!("{item:?}")), json!(item.largest_major())])));
    for (key, item, major, pitch, by_tpi) in [
        ("coarse-m8", Item::IsoMetricCoarse, 8.0, 1.25, false), ("fine-m8", Item::IsoMetricFine, 8.0, 1.0, false),
        ("fine-m8-length-as-tpi", Item::IsoMetricFine, 8.0, 25.4, true),
        ("minor-float-slack", Item::IsoMetricCoarse, 8.0000005, 1.2500005, false),
        ("over-slack", Item::IsoMetricCoarse, 8.0000015, 1.25, false),
        ("unc-inches", Item::Unc, 0.25, 0.05, false), ("unc-tpi", Item::Unc, 0.25, 20.0, true),
        ("unc-outside-tpi", Item::Unc, 0.25, 20.000002, true),
        ("unj-precise", Item::Unj, 0.25, 28.0, true), ("acme-inches", Item::Acme, 0.25, 16.0, true),
        ("pipe-major", Item::Npt, 0.84, 14.0, true), ("pipe-nominal", Item::Npt, 0.5, 14.0, true),
        ("g-tpi", Item::BsppG, 20.955, 14.0, true), ("g-pitch", Item::BsppG, 20.955, 25.4 / 14.0, false),
        ("rc-representative", Item::BsptR, 20.955, 14.0, true), ("ba-pitch", Item::Ba, 0.33, 0.09, false),
        ("rd-pitch", Item::Knuckle, 40.0, 6.0, true), ("rd-rejected", Item::Knuckle, 14.0, 8.0, true),
        ("negative-diameter", Item::Unc, -1.0, 20.0, true), ("zero-pitch", Item::IsoMetricFine, 8.0, 0.0, false),
        ("nan", Item::IsoMetricFine, f64::NAN, 1.0, false), ("custom-empty", Item::Custom, 8.0, 1.0, false),
    ] {
        let value = if by_tpi { Pitch::Tpi(pitch) } else { Pitch::Length(pitch) };
        emit(key, json!({"item": format!("{item:?}"), "major": major, "pitch": pitch, "tpi": by_tpi,
            "result": item.find(major, value).ok().map(|t| t.designation())}));
    }
    for (key, item, major, pitch) in [
        ("mm-metric-coarse", Item::IsoMetricCoarse, 8.0, 1.25), ("mm-metric-fine", Item::IsoMetricFine, 8.0, 1.0),
        ("mm-within", Item::IsoMetricFine, 8.0000000005, 1.0), ("mm-outside", Item::IsoMetricFine, 8.0000000015, 1.0),
        ("mm-unified", Item::Unc, 6.35, 1.27), ("mm-inch-pitch", Item::Unc, 0.25, 0.05),
        ("mm-npt", Item::Npt, 0.84 * 25.4, 25.4 / 14.0), ("mm-ba", Item::Ba, 0.33, 0.09),
        ("mm-invalid", Item::Custom, f64::NAN, 1.0), ("mm-empty", Item::Custom, 8.0, 1.0),
    ] {
        emit(key, json!({"item": format!("{item:?}"), "major": major, "pitch": pitch,
            "match": item.size_of(major, pitch).map(|t| t.designation()),
            "sizesAt": item.sizes_at(major).into_iter().map(|t| t.designation()).collect::<Vec<_>>() }));
    }
}
