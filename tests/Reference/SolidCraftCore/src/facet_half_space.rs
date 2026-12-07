// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the pinned finite half-space tools.

use serde_json::{Value, json};
use solidcore::faceted_exchange::decode_geometry::{HalfSpacePlane, RightPrism, rectangle_ring};
use solidcore::faceted_exchange::geometry::{Bounds, Placement};

fn placement(p: &Placement) -> Value {
    json!({"origin": p.origin, "x": p.x_axis, "z": p.z_axis})
}

fn output(p: RightPrism) -> Value {
    json!({"section": p.section, "depth": p.depth, "placement": placement(&p.placement)})
}

fn slab(key: &str, plane: &Placement, reversed: bool, bounds: Bounds, reverse_side: bool, padding: f64) {
    let result = HalfSpacePlane::from_plane(plane, reversed).slab(bounds, reverse_side, padding).map(output);
    let observation = json!({"plane": placement(plane), "reversed": reversed, "bounds": bounds,
        "reverseSide": reverse_side, "padding": padding, "prism": result});
    println!("record\t{key}\t{observation}");
}

fn bounded(key: &str, plane: &Placement, reversed: bool, bounds: Bounds,
    placed: &Placement, boundary: &[[f64; 2]], padding: f64) {
    let result = HalfSpacePlane::from_plane(plane, reversed).bounded_prism(placed, boundary, bounds, padding)
        .map(|(prism, needs_clip)| (output(prism), needs_clip));
    let observation = json!({"plane": placement(plane), "reversed": reversed, "bounds": bounds,
        "placement": placement(placed), "boundary": boundary, "padding": padding,
        "prism": result.as_ref().map(|(p, _)| p), "needsClip": result.is_some_and(|(_, clip)| clip)});
    println!("record\t{key}\t{observation}");
}

fn main() {
    let identity = Placement::default();
    let plane = Placement { origin: [0., 0., 7.], ..identity.clone() };
    let tilted = Placement { z_axis: [0.6, 0., 0.8], ..plane.clone() };
    let lateral = Placement { z_axis: [2., 0., 0.], origin: [0.25, 0., 0.], ..identity.clone() };
    let invalid = Placement { z_axis: [0.; 3], ..identity.clone() };
    let bounds = ([0., 0., 5.], [1., 2., 9.]);
    slab("inward-slab", &plane, false, bounds, false, 1.);
    slab("reversed-slab", &plane, true, bounds, false, 1.);
    slab("opposite-side", &plane, true, bounds, true, 1.);
    slab("slab-outside", &plane, false, ([0.; 3], [1.; 3]), false, 1.);
    slab("touching-bounds", &plane, false, (bounds.0, [1., 2., 7.]), false, 1.);
    slab("tilted-slab", &tilted, false, bounds, false, 0.2);
    slab("scaled-lateral-normal", &lateral, false, bounds, false, 0.1);
    slab("slab-invalid-normal", &invalid, false, bounds, false, 1.);
    slab("unordered-bound-corners", &plane, false, (bounds.1, bounds.0), false, 0.5);
    let ring = rectangle_ring(2., 6., 0.);
    bounded("cut-upper-end", &plane, true, bounds, &identity, &ring, 1.);
    bounded("cut-lower-end", &plane, false, bounds, &identity, &ring, 1.);
    bounded("tilted-needs-clip", &tilted, false, bounds, &identity, &ring, 1.);
    let reverse_axis = Placement { origin: [2., 3., 12.], z_axis: [0., 0., -1.], ..identity.clone() };
    bounded("reversed-prism-axis", &plane, false, bounds, &reverse_axis, &ring, 0.25);
    bounded("bounded-outside", &plane, false, ([0.; 3], [1.; 3]), &identity, &ring, 1.);
}
