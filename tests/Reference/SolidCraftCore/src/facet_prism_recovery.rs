// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the pinned box and prism recognition from faceted sources.

use serde_json::{Value, json};
use solidcore::faceted_exchange::decode_geometry::{RightPrism, box_from_corners, prism_from_faces};
use solidcore::faceted_exchange::mesh::Mesh;

fn prism(value: RightPrism) -> Value {
    json!({"section": value.section, "depth": value.depth, "origin": value.placement.origin,
        "x": value.placement.x_axis, "z": value.placement.z_axis})
}

fn box_case(key: &str, positions: &[[f64; 3]]) {
    let observation = json!({"points": positions, "prism": box_from_corners(positions).map(prism)});
    println!("record\t{key}\t{observation}");
}

fn face_case(key: &str, points: &[[f64; 3]], faces: &[[u32; 3]], volume: f64) {
    let observation = json!({"points": points, "triangles": faces, "volume": volume,
        "prism": prism_from_faces(points, faces, volume).map(prism)});
    println!("record\t{key}\t{observation}");
}

fn main() {
    let corners = [[0., 0., 0.], [3., 0., 0.], [0., 4., 0.], [0., 0., 5.],
        [3., 4., 0.], [3., 0., 5.], [0., 4., 5.], [3., 4., 5.]];
    box_case("box", &corners);
    let rotated = corners.map(|[x, y, z]| [10. + 0.6*x - 0.8*y, -20. + 0.8*x + 0.6*y, 5. + z]);
    box_case("rotated-box", &rotated);
    let mut reordered = corners;
    reordered.reverse();
    box_case("reordered-box", &reordered);
    let mut repeated = corners.to_vec();
    repeated.push([0.0009, -0.0009, 0.0009]);
    box_case("repeated-box-corner", &repeated);
    repeated.push([0.0011, 0., 0.]);
    box_case("extra-box-corner", &repeated);
    box_case("missing-box-corner", &corners[..7]);
    let mut distorted = corners;
    distorted[7][0] += 0.01;
    box_case("distorted-box", &distorted);
    box_case("sheared-box", &corners.map(|[x, y, z]| [x + z * 0.2, y, z]));

    let points = [[0., 0., 0.], [2., 0., 0.], [0., 3., 0.], [0., 0., 4.], [2., 0., 4.], [0., 3., 4.]];
    let faces = [[0, 2, 1], [3, 4, 5], [0, 1, 4], [0, 4, 3], [1, 2, 5], [1, 5, 4], [2, 0, 3], [2, 3, 5]];
    face_case("triangle-prism", &points, &faces, 12.);
    let tilted = points.map(|[x, y, z]| [12. + x, -20. + 0.6*y - 0.8*z, 70. + 0.8*y + 0.6*z]);
    face_case("tilted-prism", &tilted, &faces, 12.);
    face_case("volume-within-tolerance", &points, &faces, 12.0009);
    face_case("wrong-volume", &points, &faces, 8.);
    face_case("negative-volume", &points, &faces, -12.);
    let mut malformed = faces;
    malformed[0][1] = 15;
    face_case("missing-facet-corner", &points, &malformed, 12.);
    malformed[0] = [0, 0, 1];
    face_case("collapsed-facet", &points, &malformed, 12.);
    face_case("skew-sides", &points.map(|[x,y,z]| [x + 0.3*z, y, z]), &faces, 12.);
    let too_many = (0..4097).map(|i| faces[i % faces.len()]).collect::<Vec<_>>();
    // Keep the fixture compact by recording the repeated face pattern with its count.
    let result = json!({"points": points, "triangles": faces, "volume": 12., "count": too_many.len(),
        "prism": prism_from_faces(&points, &too_many, 12.).map(prism)});
    println!("record\tface-count-limit\t{result}");
    let tube = Mesh::hollow_tube(&[[0., 0., 0.], [0., 0., 15.]], 3., 2., 8).unwrap();
    face_case("multi-ring-cap", tube.positions(), tube.triangles(), tube.volume_mm3());
}
