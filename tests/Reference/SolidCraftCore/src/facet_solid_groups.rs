// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes grouping between closely contacting closed source islands.

use serde_json::{Value, json};
use solidcore::faceted_exchange::mend::solids;
use solidcore::faceted_exchange::mesh::Mesh;

fn mesh(value: &Mesh) -> Value {
    json!({"points": value.positions(), "triangles": value.triangles()})
}

fn capture(key: &str, input: &Mesh) {
    let result = solids(input);
    println!("record\t{key}\t{}", json!({"input": mesh(input), "solids": result.iter().map(mesh).collect::<Vec<_>>()}));
}

fn cuboid(x: f64, y: f64, z: f64) -> Mesh {
    let (h, k, l) = (x+1., y+1., z+1.);
    let points = vec![[x,y,z],[h,y,z],[h,k,z],[x,k,z],[x,y,l],[h,y,l],[h,k,l],[x,k,l]];
    let triangles = vec![[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
    Mesh::new(points, triangles)
}

fn pair(x: f64, y: f64, z: f64) -> Mesh {
    let mut mesh = cuboid(0., 0., 0.);
    mesh.append(&cuboid(x, y, z));
    mesh
}

fn main() {
    capture("face-contact", &pair(1.01, 0., 0.));
    capture("face-gap-above-tolerance", &pair(1.03, 0., 0.));
    capture("partial-face-contact", &pair(1.01, 0.4, 0.4));
    capture("near-edge-without-area", &pair(1.005, 1.005, 0.));
    capture("near-corner-without-area", &pair(1.005, 1.005, 1.005));
    capture("contact-below-area-tolerance", &pair(1.005, 0.9995, 0.));
    let mut bridge = pair(2.02, 0., 0.);
    bridge.append(&cuboid(1.01, 0., 0.));
    capture("transitive-face-contact", &bridge);
    let mut flat = cuboid(0., 0., 0.);
    flat.push_face(&[[4.,1.,1.],[5.,1.,1.],[4.,2.,1.]], &[[0,1,2],[0,2,1]]);
    capture("closed-zero-volume-sheet", &flat);
    let mut open = cuboid(0., 0., 0.);
    open.push_face(&[[4.,1.,1.],[5.,1.,1.],[4.,2.,1.]], &[[0,1,2]]);
    capture("open-boundary", &open);
    let (offset, radius, depth, sides) = (2.005, 1., 2., 512);
    let mut large = Mesh::tube(&[[0.; 3], [0., 0., depth]], radius, sides);
    large.append(&Mesh::tube(&[[offset, 0., 0.], [offset, 0., depth]], radius, sides));
    let grouped = solids(&large);
    println!("record\tface-pair-budget\t{}", json!({"offset": offset, "radius": radius, "depth": depth, "sides": sides,
        "groups": grouped.len(), "triangles": grouped.iter().map(|part| part.triangles().len()).collect::<Vec<_>>()}));
}
