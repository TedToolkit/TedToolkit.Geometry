// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the formatting of listed, off-list and fully specified callouts.

use serde_json::{Value, json};
use solidcore::threads::catalogue::{self, Item};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn main() {
    use Item::{Acme, BsptR, ButtressInch, ButtressMetric, Custom, IsoMetricCoarse as M, IsoMetricFine as Fine, Mj,
        Npt, StubAcme, Trapezoidal, Unc, Uns};

    for (key, item, major, pitch) in [
        ("coarse-listed", M, 8.0, 1.25), ("fine-listed", Fine, 8.0, 1.0), ("coarse-fine-pitch", M, 8.0, 1.0),
        ("metric-off-list", M, 8.5, 1.0), ("metric-six-decimals", Fine, 8.500001, 1.000001),
        ("metric-within-nanometres", Fine, 8.5000010005, 1.0), ("metric-not-nanometres", Fine, 8.50000101, 1.0),
        ("metric-missing-root", M, 1.0, 0.99), ("metric-diameter-too-big", M, 10001.0, 1.0),
        ("metric-zero-diameter", M, 0.0, 1.0), ("metric-nan-pitch", M, 8.0, f64::NAN), ("metric-coarse-pitch-invalid", Fine, 8.0, 8.1),
        ("mj-off-list", Mj, 7.0, 0.9), ("trapezoidal-off-list", Trapezoidal, 25.0, 5.0),
        ("trapezoidal-pitch-off-plan", Trapezoidal, 25.0, 5.123), ("buttress-metric", ButtressMetric, 25.0, 5.0),
        ("unc-listed", Unc, 6.35, 25.4 / 20.0), ("unc-unavailable", Unc, 6.35, 25.4 / 21.0),
        ("uns-off-list", Uns, 6.35, 25.4 / 21.0), ("uns-cross-series", Uns, 6.35, 25.4 / 20.0),
        ("acme-decimal-spelling", Acme, 3.5900 * 25.4, 25.4 / 6.75),
        ("acme-mixed-fraction", Acme, 1.25 * 25.4, 25.4 / 6.5),
        ("acme-inch-grid-reject", Acme, (1.25 + 2e-6) * 25.4, 25.4 / 6.5),
        ("stub-pitch-grid-reject", StubAcme, 0.5 * 25.4, 25.4 / 6.251),
        ("buttress-decimal-spelling", ButtressInch, 3.5900 * 25.4, 25.4 / 6.75),
        ("buttress-fraction", ButtressInch, 2.5 * 25.4, 25.4 / 7.0),
        ("npt-listed", Npt, 0.84 * 25.4, 25.4 / 14.0), ("iso-taper-listed", BsptR, 20.955, 25.4 / 14.0),
        ("custom-no-size", Custom, 10.0, 1.5),
    ] {
        let written = item.write_size(major, pitch).ok();
        let read_back = written.as_ref().and_then(|d| catalogue::read(d).ok().map(|r| r.thread.designation()));
        emit(key, json!({"item": format!("{item:?}"), "major": major, "pitch": pitch, "written": written, "read": read_back}));
    }

    let long = "g".repeat(65);
    let max = "g".repeat(64);
    for (key, designation, class, left_hand) in [
        ("metric-class", "M8x1", Some("6g"), true), ("metric-alias", "m8x1.25", None, false),
        ("unified-class", "1-1/8-7 UNC", Some("2A"), true), ("typed-case-normalization", "1/4-20 unc-2a-lh", Some("2B"), false),
        ("pipe-mate", "rc1/2", None, true), ("source-hand", "Acme 1/4-16 LH", None, false),
        ("strict-class-reject", "M8-5g", None, true), ("strict-symbol-reject", "1/4-20 UNF", None, false),
        ("strict-repeated-reject", "M8-6g6g", None, false),
        ("class-kept-verbatim", "M8", Some(" 6g "), false), ("empty-class", "M8", Some(""), false),
        ("max-class-bytes", "M8", Some(max.as_str()), true), ("over-class-bytes", "M8", Some(long.as_str()), false),
        ("unicode-class-over-limit", "M8", Some("ééééééééééééééééééééééééééééééééé"), false),
        ("decimal-read-acme", "3.59-6.75 ACME", None, false), ("decimal-read-buttress", "3.59-6.75 BUTT", None, false),
    ] {
        let formatted = catalogue::read_as_written(designation).ok().and_then(|r| r.thread.spelled(class, left_hand).ok());
        emit(key, json!({"designation": designation, "class": class, "leftHand": left_hand, "written": formatted}));
    }
}
