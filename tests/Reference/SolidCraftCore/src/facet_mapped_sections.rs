// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes interchange profile outlines and scaled and reflected frames.

use serde_json::{Value, json};
use solidcore::faceted_exchange::decode_geometry::{AxisMap, Frame, c_profile, circle_ring, i_profile,
    inner_circle_ring, mapped_axes, rectangle_ring, rigid_placement, u_profile};
use solidcore::faceted_exchange::geometry::Placement;

fn placement(p: &Placement) -> Value {
    json!({"origin": p.origin, "x": p.x_axis, "z": p.z_axis})
}

fn mapped(key: &str, outer: &Placement, map: Option<AxisMap>, inner: &Placement, position: &Placement, direction: [f64; 3]) {
    let frame = Frame::mapped(outer.clone(), map, inner.clone());
    let probe = [3., 2., 4.];
    let ring = vec![[1., 1.], [-2., 1.], [-1., -3.]];
    let depth = 4.;
    let output = frame.sweep(position, direction, depth).map(|image|
        json!({"placement": placement(&image.placement), "direction": image.direction, "depth": image.depth, "ring": image.ring(ring.clone())}));
    let result = json!({"outer": placement(outer), "map": map, "inner": placement(inner), "position": placement(position),
        "probe": probe, "point": frame.point(probe), "folded": frame.as_placement().as_ref().map(placement),
        "direction": direction, "depth": depth, "ring": ring, "sweep": output});
    println!("record\t{key}\t{result}");
}

fn basis(key: &str, origin: [f64; 3], normal: Option<[f64; 3]>, reference: Option<[f64; 3]>) {
    let axes = mapped_axes(reference, None, normal, [2., -3., 4.]);
    let result = json!({"origin": origin, "normal": normal, "reference": reference,
        "placement": placement(&rigid_placement(origin, normal, reference)), "scales": [2., -3., 4.], "axes": axes});
    println!("record\t{key}\t{result}");
}

fn main() {
    let identity = Placement::default();
    let inner = Placement { origin: [4., -1., 5.], ..identity.clone() };
    let outer = Placement { origin: [8., 0., 3.], x_axis: [0., 1., 0.], ..identity.clone() };
    let angled = Placement { x_axis: [0.6, 0.8, 0.], ..identity.clone() };
    let z = [0., 0., 1.];
    mapped("nested-rigid", &outer, None, &inner, &identity, z);
    let axes = mapped_axes(None, None, None, [2., -3., 5.]);
    mapped("nested-reflection", &outer, Some((axes, [1., 2., 0.])), &inner, &identity, z);
    mapped("reflected-oblique-direction", &outer, Some((axes, [3., 8., -1.])), &inner, &identity, [2., -3., 4.]);
    mapped("rotated-profile-under-nonuniform-map", &outer, Some((axes, [0.; 3])), &inner, &angled, z);
    let rotation = [[0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]];
    mapped("folded-rotated-map", &outer, Some((rotation, [1., 2., 3.])), &inner, &angled, z);
    let shear = [[1., 0., 0.], [0.2, 1., 0.], [0., 0., 1.]];
    mapped("sheared-mid-frame", &outer, Some((shear, [0.; 3])), &inner, &identity, z);
    let collapse = mapped_axes(None, None, None, [0., 2., 3.]);
    mapped("collapsed-axis", &outer, Some((collapse, [0.; 3])), &inner, &identity, z);

    basis("basis-from-normal-and-reference", [1., 3., 4.], Some([0., 0., 3.]), Some([6., 8., 2.]));
    basis("basis-fallback-parallel-reference", [0.; 3], Some([9., 0., 0.]), Some([1., 0., 0.]));
    basis("basis-degenerate-and-missing", [0.; 3], Some([0.; 3]), None);
    let circle = circle_ring(7., 11);
    let result = json!({"rectangle": rectangle_ring(6., 10., 1.), "circle": circle, "bore": inner_circle_ring(&circle, 7., 2.),
        "i": i_profile(8., 10., 2., 1.), "c": c_profile(12., 8., 1., 3.), "cShort": c_profile(12., 8., 1., 0.5),
        "u": u_profile(12., 8., 2., 1.5)});
    println!("record\tsection-families\t{result}");
}
