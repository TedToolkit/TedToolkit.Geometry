// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes planar and spatial circular sampling in the pinned interchange geometry.

use serde_json::{Value, json};
use solidcore::faceted_exchange::decode_geometry::{CurvePlane, arc_through, spatial_arc_through};

fn number(value: f64) -> Value {
    if value.is_nan() { json!("NaN") } else { json!(value) }
}

fn in_plane(key: &str, origin: [f64; 2], reference: [f64; 2], radius: f64, from: f64, to: f64, forward: bool, sides: u16) {
    let plane = CurvePlane::planar(origin, reference);
    let at = [origin[0] + 3., origin[1] - 4.];
    let points = plane.arc(radius, from, to, forward, sides);
    let local = [2.3, -1.5];
    let result = json!({"origin": origin, "reference": reference, "radius": radius, "from": number(from), "to": number(to),
        "forward": forward, "sides": sides, "points": points, "probe": at, "local": local, "angle": plane.angle(at),
        "image": plane.point(local), "trimAngle": plane.trim_angle(None, Some(at)),
        "parameterTrim": plane.trim_angle(Some(0.25), Some(at)), "circle": plane.circle(radius, sides)});
    println!("record\t{key}\t{result}");
}

fn in_space(key: &str, origin: [f64; 3], normal: Option<[f64; 3]>, reference: Option<[f64; 3]>, sides: u16) {
    let plane = CurvePlane::spatial(origin, normal, reference);
    let at = [origin[0] + 4., origin[1] + 2., origin[2] - 1.5];
    let local = [1., 2.];
    let (from, to) = (2.2, 1.1);
    let result = json!({"origin": origin, "normal": normal, "reference": reference, "radius": 4., "from": from, "to": to,
        "forward": false, "sides": sides, "points": plane.arc(4., from, to, false, sides),
        "probe": at, "local": local, "angle": plane.angle(at), "image": plane.point(local),
        "trimAngle": plane.trim_angle(None, Some(at)), "parameterTrim": plane.trim_angle(Some(-0.3), Some(at)),
        "circle": plane.circle(4., sides)});
    println!("record\t{key}\t{result}");
}

fn through_2d(key: &str, a: [f64; 2], b: [f64; 2], c: [f64; 2], sides: u16) {
    println!("record\t{key}\t{}", json!({"input": [a,b,c], "sides": sides, "points": arc_through(a,b,c,sides)}));
}

fn through_3d(key: &str, a: [f64; 3], b: [f64; 3], c: [f64; 3], sides: u16) {
    println!("record\t{key}\t{}", json!({"input": [a,b,c], "sides": sides, "points": spatial_arc_through(a,b,c,sides)}));
}

fn main() {
    in_plane("planar-wrap", [2., -3.], [0., 5.], 3., 5.8, 0.4, true, 16);
    in_plane("equal-angles-turn", [2., -3.], [0., 0.], 3., 1.2, 1.2, false, 10);
    in_plane("huge-trim-limited", [0., 0.], [1., 1.], 3., 0.5, 1e100, true, 20);
    in_plane("tiny-span-minimum", [0., 0.], [1., 0.], 3., 0., 1e-5, true, 7);
    in_plane("nonfinite-angle", [0., 0.], [1., 0.], 3., f64::NAN, 1., true, 7);
    in_plane("too-few-samples", [0., 0.], [1., 0.], 3., 0., 1., true, 2);
    in_space("inclined-plane", [7., -3., 4.], Some([1., 2., 3.]), Some([-3., 5., 4.]), 20);
    in_space("parallel-reference", [7., -3., 4.], Some([4., 0., 0.]), Some([1., 0., 0.]), 8);
    in_space("fallback-plane", [0.; 3], Some([0.; 3]), None, 12);
    through_2d("counterclockwise-triple", [1., 0.], [0., 1.], [-1., 0.], 16);
    through_2d("clockwise-major-triple", [1., 0.], [0., -1.], [0., 1.], 16);
    through_2d("collinear-planar", [0., 0.], [1., 1.], [2., 2.], 12);
    through_2d("undersampled-triple", [1., 0.], [0., 1.], [-1., 0.], 2);
    through_3d("spatial-triple", [7., 3., 1.], [7., 1., 3.], [7., -1., 1.], 20);
    through_3d("collinear-spatial", [0., 1., 2.], [1., 2., 3.], [2., 3., 4.], 20);
}
