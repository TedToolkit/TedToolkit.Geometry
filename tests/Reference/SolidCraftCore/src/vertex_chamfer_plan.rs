// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the pinned prepared-corner vertex chamfer planner.

use serde_json::{Value, json};
use solidcore::Vec3;
use solidcore::vertex_chamfer as k;
use solidcore_ops::vertex_chamfer as ops;

fn v(p: [f64; 3]) -> Vec3 { Vec3::new(p[0], p[1], p[2]) }

fn corner(vertex: usize, at: [f64; 3], edges: [(usize, [f64; 3]); 3], distances: [f64; 3]) -> ops::Corner {
    ops::Corner { vertex, pick: at, at, edges: edges.into_iter().map(|(edge, far)| ops::CornerEdge { edge, far: Some(far) }).collect(), distances }
}

fn observe(key: &str, corners: &[ops::Corner], reach: f64) {
    let input = corners.iter().map(|c| json!({"vertex": c.vertex, "at": c.at, "pick": c.pick, "distances": c.distances,
        "edges": c.edges.iter().map(|e| json!([e.edge, e.far])).collect::<Vec<_>>() })).collect::<Vec<_>>();
    let kernel = corners.iter().map(|c| k::Corner { vertex: c.vertex, pick: v(c.pick), at: v(c.at), distances: c.distances,
        edges: c.edges.iter().map(|e| k::CornerEdge { edge: e.edge, far: e.far.map(v) }).collect() }).collect::<Vec<_>>();
    let (cuts, refused, message) = match ops::plan(corners, reach) {
        Ok(cuts) => (cuts.iter().map(cut).collect::<Vec<_>>(), None, None),
        Err(reason) => {
            let refusal = match k::plan(&kernel, reach).unwrap_err() {
                k::Refusal::NoVertex { .. } => "NoVertex",
                k::Refusal::Twice { .. } => "Twice",
                k::Refusal::NotThreeEdges { .. } => "NotThreeEdges",
                k::Refusal::Curved { .. } => "Curved",
                k::Refusal::Distance { .. } => "Distance",
                k::Refusal::TooLong { .. } => "TooLong",
                k::Refusal::Flat { .. } => "Flat",
                k::Refusal::Overlap { .. } => "Overlap",
            };
            (Vec::new(), Some(refusal), Some(reason.0))
        }
    };
    println!("record\t{key}\t{}", json!({"corners": input, "reach": reach, "cuts": cuts, "refused": refused, "message": message}));
}

fn cut(c: &ops::Cut) -> Value {
    json!({"vertex": c.vertex, "edges": c.edges, "points": c.points, "plane": c.plane, "tool": c.tool, "volume": c.volume, "area": c.area})
}

fn main() {
    let cube = corner(100, [0.0; 3], [(5, [0.0, 0.0, 12.0]), (3, [10.0, 0.0, 0.0]), (4, [0.0, 8.0, 0.0])], [1.0, 2.0, 3.0]);
    observe("orthogonal", &[cube.clone()], 0.0);
    let turned = corner(19, [1.0, 2.0, 3.0], [(54, [6.0, 7.0, 3.0]), (52, [-4.0, 7.0, 3.0]), (53, [1.0, 2.0, 9.0])], [1.2, 0.6, 2.5]);
    observe("axis-tie", &[turned.clone()], 0.0);
    let mut reversed = turned;
    reversed.edges.reverse();
    observe("axis-tie-reversed", &[reversed], 0.0);
    observe("skew-translated", &[corner(22, [50.0, -30.0, 20.0], [(43, [55.0, -29.0, 20.6]), (42, [51.2, -25.0, 19.5]),
        (41, [50.8, -30.8, 25.0])], [0.8, 1.4, 1.2])], 0.0);

    let second = corner(101, [10.0, 0.0, 0.0], [(8, [10.0, 0.0, 12.0]), (3, [0.0;3]), (7, [10.0, 8.0, 0.0])], [2.0, 1.0, 3.0]);
    observe("separate-cuts-on-shared-edge", &[cube.clone(), second.clone()], 0.0);
    let mut touch = second;
    touch.distances[0] = 9.0;
    observe("touching-cuts-on-shared-edge", &[cube.clone(), touch.clone()], 0.0);
    touch.distances[0] = 9.25;
    observe("overlapping-cuts-on-shared-edge", &[cube.clone(), touch], 0.0);

    let mut pick = cube.clone();
    pick.pick[0] = 0.125;
    observe("pick-within", &[pick.clone()], 0.125);
    observe("pick-outside", &[pick], 0.124);
    observe("negative-reach", &[cube.clone()], -0.01);
    observe("twice", &[cube.clone(), cube.clone()], 0.0);
    let mut bad = cube.clone();
    bad.edges.pop();
    observe("two-edges", &[bad], 0.0);
    let mut curved = cube.clone();
    curved.edges[0].far = None;
    observe("curved-edge", &[curved], 0.0);
    let mut flat = cube.clone();
    flat.edges[0].far = Some([5.0, 8.0, 0.0]);
    observe("coplanar", &[flat], 0.0);
    let mut zero_edge = cube.clone();
    zero_edge.edges[0].far = Some(cube.at);
    observe("zero-length-edge", &[zero_edge], 0.0);
    for (key, distance) in [("zero-distance", 0.0), ("negative-distance", -1.0), ("distance-at-end", 10.0), ("distance-near-end", 9.999)] {
        let mut sample = cube.clone();
        sample.distances[0] = distance;
        observe(key, &[sample], 0.0);
    }
    let mut invalid_distance = cube.clone();
    invalid_distance.distances[0] = f64::NAN;
    observe("nonfinite-distance", &[invalid_distance], 0.0);
    let mut invalid_pick = cube.clone();
    invalid_pick.pick[2] = f64::NAN;
    observe("nonfinite-pick", &[invalid_pick], 0.0);
    observe("nonfinite-reach", &[cube], f64::NAN);
    observe("empty", &[], -1.0);
}
