// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the pinned edge-connected facet partition and its closure classification.

use serde_json::json;
use solidcore_record::facets::components;

fn main() {
    let tetrahedron = [[0, 2, 1], [1, 2, 3], [0, 3, 2], [0, 1, 3]];
    for (key, triangles) in [
        ("empty", vec![]),
        ("tetrahedron", tetrahedron.to_vec()),
        ("interleaved-vertex-contact", vec![tetrahedron[0], [0, 5, 6], tetrahedron[1], tetrahedron[2], tetrahedron[3]]),
        ("same-edge-direction", vec![[2, 4, 7], [2, 4, 9]]),
        ("collapsed-edge", vec![[1, 1, 2]]),
        ("collapsed-triangle", vec![[8, 8, 8]]),
        ("opposite-edge", vec![[0, 1, 2], [1, 0, 3]]),
        ("opposite-coincident-triangles", vec![[0, 1, 2], [0, 2, 1]]),
        ("three-uses", vec![[0, 1, 2], [1, 0, 3], [0, 1, 4]]),
        ("mixed-fan-and-open", vec![[0, 1, 2], [10, 11, 12], [1, 0, 3], [11, 10, 13], [0, 1, 4]]),
        ("maximum-vertex-identifiers", vec![[0, u32::MAX, u32::MAX - 1], [u32::MAX - 1, u32::MAX, 7]]),
        ("source-order", vec![[0, 1, 2], [4, 5, 6], [2, 1, 3], [6, 5, 7], [2, 3, 9], [7, 5, 10]]),
    ] {
        let groups = components(&triangles).into_iter().map(|c| json!({"closure": format!("{:?}", c.closure), "triangles": c.triangles})).collect::<Vec<_>>();
        println!("record\t{key}\t{}", json!({"triangles": triangles, "components": groups}));
    }
}
