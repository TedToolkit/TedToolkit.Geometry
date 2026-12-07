// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes size selection and the geometry limits that participate in a fit.

use serde_json::{Value, json};
use solidcore::threads::{Side, catalogue::{self, FitRule, Item, Thread}};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn span_row(t: Thread) -> Value {
    json!([t.designation(), t.span(Side::External).ok(), t.span(Side::Internal).ok(), t.default_tap_drill().ok()])
}

fn main() {
    use FitRule::{DrillOnly, Nominal};
    use Item::{Acme, BsppG, BsptR, Custom, IsoMetricCoarse as M, IsoMetricFine as Fine, Knuckle, Npt, Pg, StiInch, Trapezoidal, Unc};
    use Side::{External as Shaft, Internal as Hole};

    for item in Item::ALL {
        let sizes = item.threads();
        if sizes.is_empty() {
            emit(&format!("{item:?}"), json!([]));
            continue;
        }
        let mut indexes = vec![0, sizes.len() / 2, sizes.len() - 1];
        indexes.dedup();
        emit(&format!("{item:?}"), json!(indexes.into_iter().map(|i| span_row(sizes[i])).collect::<Vec<_>>()));
    }
    emit("BsptInternal", json!(BsptR.threads_on(Hole).into_iter().map(span_row).collect::<Vec<_>>()));

    for (key, item, diameter, side, rule) in [
        ("metric-nominal", M, 12.0, Hole, Nominal), ("metric-drill-only", M, 12.0, Hole, DrillOnly),
        ("metric-coarse-drill", M, 6.8, Hole, Nominal), ("metric-coarse-shaft", M, 6.35, Shaft, Nominal),
        ("metric-fine-first-pitch", Fine, 8.0, Hole, Nominal), ("metric-nominal-within", M, 12.0000005, Hole, Nominal),
        ("metric-nominal-outside", M, 12.0000015, Hole, Nominal), ("metric-tie", M, 13.5, Shaft, Nominal),
        ("coarse-past-standard", M, 69.0, Shaft, Nominal), ("coarse-past-seventy", M, 75.0, Shaft, Nominal),
        ("coarse-hundred-shaft", M, 100.0, Shaft, Nominal), ("coarse-hundred-hole", M, 100.0, Hole, Nominal),
        ("coarse-hundred-fifty", M, 150.0, Shaft, Nominal), ("coarse-upper-bound", M, 300.0, Shaft, Nominal),
        ("coarse-above-span", M, 301.0, Shaft, Nominal), ("coarse-below-span", M, 0.0001, Hole, DrillOnly),
        ("unified-shaft", Unc, 6.35, Shaft, Nominal), ("unified-drill", Unc, 0.201 * 25.4, Hole, Nominal),
        ("unified-nearest", Unc, 10.0, Shaft, Nominal), ("unified-past-coarse", Unc, 127.0, Shaft, Nominal),
        ("taper-shaft", BsptR, 20.955, Shaft, Nominal), ("taper-nominal-hole", BsptR, 20.955, Hole, Nominal),
        ("taper-nearest-hole", BsptR, 18.4, Hole, Nominal), ("parallel-pipe-hole", BsppG, 19.0, Hole, DrillOnly),
        ("npt-shaft", Npt, 21.0, Shaft, Nominal), ("npt-drill", Npt, 17.5, Hole, DrillOnly),
        ("knuckle-shaft", Knuckle, 40.0, Shaft, Nominal), ("pg-drill", Pg, 20.0, Hole, DrillOnly),
        ("trapezoidal-hole", Trapezoidal, 40.0, Hole, Nominal), ("acme-hole", Acme, 12.7, Hole, Nominal),
        ("sti-inch-shaft", StiInch, 10.0, Shaft, Nominal), ("sti-inch-hole", StiInch, 7.0, Hole, DrillOnly),
        ("custom-shaft", Custom, 10.0, Shaft, Nominal), ("custom-hole", Custom, 8.4, Hole, Nominal),
        ("zero-diameter", M, 0.0, Shaft, Nominal), ("negative-diameter", M, -3.0, Hole, DrillOnly),
        ("nan-diameter", M, f64::NAN, Shaft, Nominal), ("infinite-diameter", M, f64::INFINITY, Hole, DrillOnly),
    ] {
        let selected = item.fit(diameter, side, rule).map(|t| t.designation());
        emit(key, json!({"item": format!("{item:?}"), "diameter": diameter, "side": format!("{side:?}"),
            "rule": format!("{rule:?}"), "result": selected}));
    }
    for (key, designation, diameter, side) in [
        ("metric-at-major", "M8", 8.0, Shaft), ("metric-border-shaft", "M8", 6.75, Shaft),
        ("metric-outside-shaft", "M8", 6.5, Shaft), ("metric-border-hole", "M8", 9.25, Hole),
        ("metric-outside-hole", "M8", 9.3, Hole), ("metric-hole-drill-near", "M8", 6.3, Hole),
        ("metric-mid-size", "M14", 14.6, Shaft), ("metric-off-list-face", "M8.5x1", 8.5, Shaft),
        ("off-list-unc", "1/4-21 UNC", 6.35, Shaft), ("npt-face", "1/2 NPT", 19.7, Shaft),
        ("custom-face", "Custom 10x1.5x60", 10.0, Shaft), ("custom-away", "Custom 10x1.5x60", 12.0, Shaft),
        ("thread-nan-face", "M8", f64::NAN, Hole),
    ] {
        let result = catalogue::find(designation).unwrap().fits(side, diameter).ok();
        emit(key, json!({"designation": designation, "diameter": diameter, "side": format!("{side:?}"), "result": result}));
    }
}
