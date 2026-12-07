// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the whole pinned source-mesh join pipeline.

use serde_json::{Value, json};
use solidcore::faceted_exchange::geometry::{Placement, ProfileExtrusion};
use solidcore::faceted_exchange::mend::{islands, join, shown_closed};
use solidcore::faceted_exchange::mesh::Mesh;

fn mesh(value: &Mesh) -> Value {
    json!({"points": value.positions(), "triangles": value.triangles()})
}

fn block(x: f64, y: f64, z: f64, size: [f64; 3]) -> Mesh {
    let placement = Placement { origin: [x,y,z], ..Placement::default() };
    let profile = [[0.,0.],[size[0],0.],[size[0],size[1]],[0.,size[1]]];
    ProfileExtrusion { placement: &placement, profile: &profile, holes: &[], analytic_rings: &[],
        direction: [0.,0.,1.], depth_mm: size[2] }.to_mesh()
}

fn compare(key: &str, parts: &[Mesh]) {
    let result = join(parts);
    let observation = json!({"parts": parts.iter().map(mesh).collect::<Vec<_>>(), "mesh": mesh(&result),
        "closed": shown_closed(&result), "volume": result.volume_mm3(), "area": result.area_mm2(), "islands": islands(&result).len()});
    println!("record\t{key}\t{observation}");
}

fn main() {
    let first = block(0., 0., 0., [100.; 3]);
    compare("nothing-to-join", &[]);
    compare("single-block", &[first.clone()]);
    compare("coincident-blocks-once", &[first.clone(), first.clone()]);
    let adjacent = block(100., 0., 0., [50.,100.,100.]);
    compare("whole-face-contact", &[first.clone(), adjacent.clone()]);
    compare("partial-face-contact", &[first.clone(), block(100., 35., 10., [60., 40., 70.])]);
    compare("edge-contact", &[first.clone(), block(100., 100., 0., [100.; 3])]);
    compare("two-detached-blocks", &[first.clone(), block(130., 0., 0., [100.; 3])]);
    let all = [first.clone(), block(100.,0.,0.,[100.;3]), block(100.,100.,0.,[100.;3]), block(0.,100.,0.,[100.;3])];
    let mut shell = Mesh::default();
    for part in &all[..3] { shell.append(part); }
    compare("self-edge-contact", &[shell]);
    compare("four-blocks-in-contact", &all);
    let mut shifted = adjacent;
    shifted.map_positions(|[x,y,z]| if x < 101. { [100.0006,y,z] } else { [x,y,z] });
    compare("near-face-contact", &[block(0.,0.,0.,[100.0004,100.,100.]), shifted]);

    let corners = [[0.,0.,0.],[1000.,0.,0.],[1000.,0.,1500.],[0.,0.,1500.]];
    let mut pane = Mesh::default();
    pane.push_face(&corners, &[[0,1,2],[0,2,3]]);
    pane.push_face(&corners, &[[0,2,1],[0,3,2]]);
    compare("two-sided-pane", &[pane]);
    let mut inverted = first.clone();
    inverted.turn_inside_out();
    compare("inside-out-block", &[inverted]);
    let mut mixed = first.triangles().to_vec();
    for triangle in mixed.iter_mut().take(2) { triangle.swap(1, 2); }
    compare("mixed-face-winding", &[Mesh::new(first.positions().to_vec(), mixed)]);
    compare("single-missing-face", &[Mesh::new(first.positions().to_vec(), first.triangles()[..11].to_vec())]);
    compare("open-boundary", &[Mesh::new(first.positions().to_vec(), first.triangles()[..10].to_vec())]);
    let mut fin = first;
    fin.push_face(&[[0.,0.,0.],[100.,0.,0.],[40.,0.,0.]], &[[0,1,2],[1,0,2]]);
    compare("zero-area-fin", &[fin]);
}
