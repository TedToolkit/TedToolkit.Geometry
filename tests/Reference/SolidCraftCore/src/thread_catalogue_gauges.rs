// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes catalogue gauge dispatch and basic or class-specific tap-drill ranges.

use serde_json::{Value, json};
use solidcore::threads::{Side, catalogue::{self, Class, Item, Thread}, pipe};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn gauge(t: Thread, c: Class) -> Option<Value> {
    Some(match t.taper(c).ok()? {
        pipe::Taper::Iso(g) => json!(["Iso", [g.gauge_diameters.major, g.gauge_diameters.pitch_diameter,
            g.gauge_diameters.minor, g.gauge_diameters.pitch_exact, g.gauge_diameters.height],
            g.tolerance.in_quarters(), g.tolerance_mm, g.gauge_length.map(|r| [r.nominal, r.min, r.max]),
            g.fitting_allowance.map(|n| n.in_quarters()), g.fitting_allowance_mm,
            g.useful_thread_min.map(|r| [r.at_nominal, r.at_shortest, r.at_longest]), g.gauge_plane_behind_face]),
        pipe::Taper::American(g) => {
            let f = g.form;
            json!(["American", format!("{:?}", g.gauged_at), g.tolerance_turns,
                [g.pitch_basic, g.pitch_min, g.pitch_max, g.taper_basic_in_per_ft], format!("{:?}", f.angle_on),
                [f.taper_min, f.taper_max, f.thread_height_min, f.thread_height_max, f.crest_truncation_min,
                 f.crest_truncation_max, f.root_truncation_min, f.root_truncation_max, f.crest_flat_min,
                 f.crest_flat_max, f.root_flat_min, f.root_flat_max, f.lead_tolerance, f.angle_tolerance_deg]])
        }
    })
}

fn row(t: Thread, c: Class) -> Value {
    json!([t.designation(), c.name(), format!("{:?}", c.side()), gauge(t, c)])
}

fn ranges(t: Thread) -> Value {
    let mut rows = vec![json!([null, null, t.tap_drill_range(None).ok()])];
    rows.extend(t.classes().into_iter().map(|c| json!([c.name(), format!("{:?}", c.side()), t.tap_drill_range(Some(&c)).ok()])));
    json!([t.designation(), rows])
}

fn main() {
    for item in [Item::BsptR, Item::Npt, Item::Nptf] {
        let threads = item.threads();
        let rows = threads.into_iter().flat_map(|t| t.classes().into_iter().map(move |c| row(t, c))).collect::<Vec<_>>();
        emit(&format!("{item:?}"), json!(rows));
    }
    let internal = Item::BsptR.threads_on(Side::Internal).into_iter()
        .flat_map(|t| t.classes().into_iter().map(move |c| row(t, c))).collect::<Vec<_>>();
    emit("BsptInternal", json!(internal));
    let r = catalogue::find("R 1/2").unwrap();
    let rc = catalogue::find("Rc 1/2").unwrap();
    let g = catalogue::find("G 1/2").unwrap();
    emit("gauge-refusals", json!([row(r, Class::Pipe(pipe::Class::Internal)), row(rc, Class::Pipe(pipe::Class::External)),
        row(g, Class::Pipe(pipe::Class::A)), row(g, Class::Pipe(pipe::Class::Internal))]));

    let samples = ["M8", "M7x0.9", "MJ4x0.7", "1/4-20 UNC", "1/4-21 UNS", "0.2500-28 UNJF", "1/4-20 STI",
        "1/2-10 ACME", "1/2-6.25 Stub ACME", "Tr 40x7", "Sq 22x5", "2.5-8 BUTT", "S25x5", "Rd 40 x 1/6",
        "Pg 7", "3/8 BSW", "25BA", "G 1/2", "R 1/2", "Rc 1/2", "Rp 1/2", "1/2 NPT", "1/2 NPTF",
        "1/2 NPSM", "1/2 NPSL", "1/2-14NPSH", "Custom 10x1.5x60"];
    let rows = samples.into_iter().map(|d| ranges(catalogue::find(d).unwrap_or_else(|e| panic!("{d}: {e}")))).collect::<Vec<_>>();
    emit("drill-ranges", json!(rows));
}
