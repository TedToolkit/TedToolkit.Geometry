// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the end ramp's two parameterizations at and outside its endpoints.

use serde_json::json;
use solidcore::blend::{foot_blend::FootRamp, weld_bead::BeadEnd};

fn main() {
    for (key, tip, full, shape) in [
        ("square", -3., 5., BeadEnd::Square),
        ("taper-from-start", -3., 5., BeadEnd::Taper),
        ("taper-from-end", 5., -3., BeadEnd::Taper),
        ("round-from-start", -3., 5., BeadEnd::Round),
        ("round-from-end", 5., -3., BeadEnd::Round),
        ("round-zero-run", 2., 2., BeadEnd::Round),
        ("taper-zero-run", 2., 2., BeadEnd::Taper),
    ] {
        let ramp = FootRamp { tip, full, shape };
        let samples: Vec<_> = [
            -4., -3., -2.999_99, -1., 0., 2., 3., 4.999_99, 5., 7.,
        ]
        .into_iter()
        .map(|parameter| {
            let leader = ramp.station_of(parameter);
            json!([parameter, ramp.share(parameter), leader, ramp.share(leader)])
        })
        .collect();
        let record = json!({ "tip": tip, "full": full, "shape": format!("{shape:?}"), "samples": samples });
        println!("record\t{key}\t{record}");
    }
}
