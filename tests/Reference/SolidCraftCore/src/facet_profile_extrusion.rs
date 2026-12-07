// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the pinned source profile extrusion and its placement.

use serde_json::{Value, json};
use solidcore::faceted_exchange::geometry::{Placement, ProfileExtrusion, boxes_overlap, heading_direction};

fn place(p: &Placement) -> Value {
    json!({"origin": p.origin, "x": p.x_axis, "z": p.z_axis})
}

fn extrusion(key: &str, profile: &[[f64; 2]], holes: &[Vec<[f64; 2]>], direction: [f64; 3], depth: f64, placement: &Placement) {
    let extrusion = ProfileExtrusion { profile, holes, analytic_rings: &[], depth_mm: depth, direction, placement };
    let mesh = extrusion.to_mesh();
    let result = json!({
        "outer": profile, "holes": holes, "direction": direction, "depth": depth, "placement": place(placement),
        "vector": extrusion.sweep_vector(), "bounds": extrusion.bounds(), "volume": extrusion.volume_mm3(),
        "straightDown": extrusion.is_straight(), "points": mesh.positions(), "triangles": mesh.triangles(),
        "meshVolume": mesh.volume_mm3(), "closed": mesh.is_closed()
    });
    println!("record\t{key}\t{result}");
}

fn placement(key: &str, parent: &Placement, child: &Placement) {
    let combined = Placement::compose(parent, child);
    let probe = [1., 2., 3.];
    let result = json!({"parent": place(parent), "child": place(child), "combined": place(&combined), "probe": probe,
        "placedPoint": combined.transform_point(probe), "placedDirection": combined.transform_dir(probe)});
    println!("record\t{key}\t{result}");
}

fn main() {
    let identity = Placement::default();
    let rotated = Placement { origin: [100., 200., 300.], x_axis: [0., 1., 0.], ..Placement::default() };
    let shift = Placement { origin: [2., 3., 4.], ..Placement::default() };
    let scaled = Placement { origin: [2., -3., 4.], x_axis: [2., 0., 0.], z_axis: [0., 1., 3.] };
    placement("identity-placement", &identity, &identity);
    placement("rotated-placement", &rotated, &shift);
    placement("scaled-placement", &scaled, &rotated);
    let square = [[0., 0.], [10., 0.], [10., 6.], [0., 6.]];
    let hole = vec![[1., 1.], [1., 3.], [4., 3.], [4., 1.]];
    extrusion("oblique-rotated", &square, &[hole.clone()], [3., 0., -4.], 10., &rotated);
    extrusion("positive-axis", &square, &[hole.clone()], [0., 0., 2.], 10., &identity);
    extrusion("negative-axis", &square, &[hole.clone()], [0., 0., -2.], 10., &shift);
    extrusion("in-plane", &square, &[], [1., 0., 0.], 10., &identity);
    extrusion("zero-direction", &square, &[], [0.; 3], 10., &identity);
    extrusion("tiny-direction", &square, &[], [0., 0., 1e-13], 10., &identity);
    extrusion("empty-profile", &[], &[], [0., 0., 1.], 10., &identity);
    extrusion("short-hole-ignored", &square, &[vec![[200., 300.], [400., 0.]]], [0., 0., 1.], 10., &rotated);
    let mut reversed = square;
    reversed.reverse();
    extrusion("reversed-rings", &reversed, &[hole.into_iter().rev().collect()], [0., 0., 1.], 10., &identity);
    let l = [[0., 0.], [400., 0.], [400., 100.], [100., 100.], [100., 300.], [0., 300.]];
    extrusion("concave-sweep", &l, &[vec![[20., 20.], [60., 20.], [60., 60.], [20., 60.]]], [0., 0., -1.], 50., &shift);
    let first = ([94., 200.0, 292.], [100., 216., 300.]);
    let second = [
        ([100., 202., 294.], [102., 209., 299.]), ([99., 202., 294.], [102., 209., 299.]),
        ([99.99999999, 202., 294.], [102., 209., 299.]),
    ];
    let tolerance = 1e-6;
    let heading = 5. * std::f64::consts::FRAC_PI_6;
    let result = json!({"first": first, "second": second, "overlaps": second.map(|b| boxes_overlap(first, b, tolerance)),
        "tolerance": tolerance, "heading": heading, "direction": heading_direction(heading)});
    println!("record\toverlap-and-heading\t{result}");
}
