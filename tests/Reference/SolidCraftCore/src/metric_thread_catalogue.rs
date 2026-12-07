// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures pinned metric nominal size membership, designations and applicable classes.

use serde_json::{Value, json};
use solidcore::threads::metric::{self, Profile, Series, Thread};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn row(thread: Thread) -> Value {
    json!([thread.diameter_hundredths(), thread.pitch_hundredths(), thread.designation()])
}

fn found(thread: Thread) -> Value {
    json!({ "series": format!("{:?}", thread.series()), "size": row(thread) })
}

fn main() {
    for series in Series::ALL {
        let threads: Vec<_> = series.threads().into_iter().map(row).collect();
        emit(&format!("{series:?}"), json!({ "name": series.name(), "form": series.profile().symbol(), "sizes": threads }));
    }
    emit("count-all", json!(metric::all_threads().len()));

    let designations = [
        "M8", " m 8 × 1,25 ", "M8 X 1", "M1,6", " m8.00x1.0000 ", "M10 x 1.",
        "M4x.5", "M4x,5", "MJ6", "mJ 6 × 1", "MJ1,6 x 0,35", "MJ17x1", "MJ18x2",
        "M5.5", "M5.5x0.5", "M11x1.25", "M32x3", "M50x4", "M75x6", "M26x1.5", "M26x2",
        "M68", "M70", "M125x8", "M135x8", "M140x8", "M300x8", "M305x8",
        "M01.60", "M8x1.005", "M8x1e0", "M+8", "M8x1X1", "M8x1,0.0", "M８", "M8x",
        "M8x1.000000000000000000000000000000000000001", "", "G 1/2",
    ];
    let parsed: Vec<_> = designations.into_iter()
        .map(|text| json!({ "text": text, "found": Thread::from_designation(text).ok().map(found) }))
        .collect();
    emit("designations", json!(parsed));

    let numeric = [
        (Profile::M, 1.6, 0.35),
        (Profile::M, 1.6000000001, 0.35),
        (Profile::M, 1.600000002, 0.35),
        (Profile::M, 10.0, 2.0),
        (Profile::M, 8.0, 1.0),
        (Profile::M, 68.0, 6.0),
        (Profile::M, 0.0, 1.0),
        (Profile::Mj, 6.0, 1.0),
        (Profile::Mj, 10.0, 0.75),
        (Profile::Mj, 18.0, 2.5),
        (Profile::Mj, 18.0, 2.0),
        (Profile::Mj, 17.0, 1.0),
        (Profile::Mj, 20.0, 3.0),
    ];
    let rows = numeric.map(|(profile, diameter, pitch)| json!({
        "form": profile.symbol(), "diameter": diameter, "pitch": pitch,
        "found": metric::find(profile, diameter, pitch).ok().map(found),
        "series": Series::ALL.map(|series| metric::find_in(series, diameter, pitch).ok().map(found))
    }));
    emit("nominals", json!(rows));

    let profiles = ["M1x0.2", "M1", "M8", "M10x1", "M36x1.5", "M125x8", "MJ5x0.8", "MJ6x1", "MJ17x1", "MJ20x2.5"];
    for text in profiles {
        let thread = Thread::from_designation(text).unwrap_or_else(|e| panic!("{text}: {e:?}"));
        let classes: Vec<_> = thread.classes().into_iter().map(|class| class.name()).collect();
        let basic = thread.basic().unwrap();
        emit(text, json!({
            "classes": classes,
            "basic": [basic.major, basic.pitch, basic.pitch_diameter, basic.minor_internal, basic.minor_external],
            "radii": basic.root_radius
        }));
    }
}
