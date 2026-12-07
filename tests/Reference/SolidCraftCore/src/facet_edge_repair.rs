// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the open-edge repair paths reached through the pinned one-part join entry.

use serde_json::json;
use solidcore::faceted_exchange::mend::{join, shown_closed};
use solidcore::faceted_exchange::mesh::Mesh;

fn capture(key: &str, points: &[[f64; 3]], triangles: &[[u32; 3]]) {
    let source = Mesh::new(points.to_vec(), triangles.to_vec());
    let mesh = join(&[source]);
    println!("record\t{key}\t{}", json!({"points": points, "triangles": triangles,
        "closed": shown_closed(&mesh), "faces": mesh.triangles().len(), "volume": mesh.volume_mm3(), "area": mesh.area_mm2()}));
}

fn main() {
    let p = [[0.,0.,0.],[4.,0.,0.],[0.,4.,0.],[0.,0.,4.],[2.,0.,0.],[0.,2.,0.]];
    let tetra = [[0,2,1],[0,1,3],[1,2,3],[2,0,3]];
    capture("already-closed", &p[..4], &tetra);
    capture("single-missing-facet", &p[..4], &tetra[..3]);
    capture("supporting-sheet-stays-open", &p[..4], &tetra[..1]);
    capture("split-a-t-junction", &p[..5], &[[0,2,1],[0,4,3],[4,1,3],[1,2,3],[2,0,3]]);
    capture("split-two-junctions", &p, &[[0,2,1],[0,4,3],[4,1,3],[1,2,3],[2,5,3],[5,0,3]]);
    let shifted = p.map(|[x,y,z]| [x + 1e8, y - 5e7, z + 3e8]);
    capture("translated-t-junction", &shifted[..5], &[[0,2,1],[0,4,3],[4,1,3],[1,2,3],[2,0,3]]);
    let mut seam = p[..4].to_vec();
    seam.push([0.003,0.003,0.003]);
    capture("near-seam-weld", &seam, &[[0,2,1],[4,1,3],[1,2,3],[2,0,3]]);
}
