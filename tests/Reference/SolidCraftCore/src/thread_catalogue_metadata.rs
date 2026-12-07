// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the public grouping and form of every aggregate thread catalogue item.

use serde_json::{Value, json};
use solidcore::threads::catalogue::{Family, Group, Item, SeriesFamily};

fn emit(key: &str, value: Value) {
    println!("record\t{key}\t{value}");
}

fn main() {
    emit("groups", json!(Group::ALL.map(|group| json!({"id": format!("{group:?}"), "name": group.name(),
        "items": group.items().into_iter().map(|item| format!("{item:?}")).collect::<Vec<_>>()}))));
    emit("families", json!(Family::ALL.map(|family| json!({"id": format!("{family:?}"), "name": family.name(),
        "items": family.items().into_iter().map(|item| format!("{item:?}")).collect::<Vec<_>>()}))));
    emit("related", json!(([SeriesFamily::IsoMetric, SeriesFamily::Unified].map(|f| json!({"id": format!("{f:?}"),
        "items": f.items().into_iter().map(|item| format!("{item:?}")).collect::<Vec<_>>()})))));
    emit("items", json!(Item::ALL.map(|item| {
        let profile = item.form();
        let sides = item.sides();
        json!({"id": format!("{item:?}"), "name": item.name(), "group": format!("{:?}", item.group()),
            "family": format!("{:?}", item.family()), "unit": format!("{:?}", item.unit()),
            "seriesFamily": item.series_family().map(|fam| format!("{fam:?}")), "offList": item.off_list_sizes(),
            "external": sides.external, "internal": sides.internal, "countsTpi": item.counts_tpi(),
            "profileName": profile.profile.name(), "profileId": format!("{:?}", profile.profile), "flanks": profile.flanks,
            "included": profile.included_angle(), "taper": profile.taper, "tip": item.tip().map(|tip| format!("{tip:?}"))})
    })));
}
