// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes acceptance and input refusals at the pinned reconstruction boundary.

use serde_json::{Value, json};
use solidcore_ops::{body::Body, mesh_fit::reconstruct_mesh};
use solidcore_record::Vec3;

type Point = [f64; 3];
type Triangle = [u32; 3];

fn number(x: f64) -> Value {
    if x.is_nan() { json!("NaN") } else { json!(x) }
}

fn reason(error: &str) -> &str {
    [
        ("tolerance must be between", "Tolerance"),
        ("more than the 50000", "TriangleLimit"),
        ("more than the 150000", "PositionLimit"),
        ("coordinates exceed", "CoordinateRange"),
        ("welding exceeds", "WeldWorkLimit"),
        ("missing triangle vertex", "MissingVertex"),
        ("no triangle of any area", "EmptySurface"),
        ("degenerate triangle", "DegenerateTriangle"),
        ("mesh must be closed", "NonManifold"),
    ].into_iter().find(|(needle, _)| error.contains(needle)).map(|(_, category)| category).unwrap_or("Other")
}

fn emit(key: &str, points: &[Point], triangles: &[Triangle], tolerance: f64) {
    let native: Vec<_> = points.iter().map(|[x,y,z]| Vec3::new(*x,*y,*z)).collect();
    let (status, kind, volume, error) = match reconstruct_mesh(&native, triangles, tolerance) {
        Ok(result) => {
            let (body, _) = Body::from_record(&result.body, true).unwrap();
            ("None".to_string(), Some(format!("{:?}", result.kind)), Some(body.volume(1e-7).unwrap()), None)
        }
        Err(error) => {
            let message = error.to_string();
            (reason(&message).to_string(), None, None, Some(message))
        }
    };
    let compact_points: Vec<_> = if points.len() > 150_000 { vec![] } else { points.iter().map(|p| p.map(number)).collect() };
    let compact_triangles = if triangles.len() > 50_000 { &[] } else { triangles };
    let observation = json!({"points": compact_points, "triangles": compact_triangles, "tolerance": number(tolerance),
        "pointCount": points.len(), "triangleCount": triangles.len(), "status": status, "kind": kind, "volume": volume, "error": error});
    println!("record\t{key}\t{observation}");
}

fn main() {
    let box_points = [[0.,0.,0.],[2.,0.,0.],[2.,3.,0.],[0.,3.,0.],[0.,0.,4.],[2.,0.,4.],[2.,3.,4.],[0.,3.,4.]];
    let box_triangles = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],
        [1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
    let tolerance = 0.05;
    emit("clean-box", &box_points, &box_triangles, tolerance);
    let wrong = box_triangles.map(|[a,b,c]| [a,c,b]);
    emit("globally-inward-box", &box_points, &wrong, tolerance);
    let mut mixed = box_triangles;
    mixed[0] = [0,1,2];
    mixed[7] = [1,5,6];
    emit("mixed-winding-box", &box_points, &mixed, tolerance);
    emit("open-box", &box_points, &box_triangles[..11], tolerance);
    let mut duplicates = box_triangles.to_vec();
    duplicates.push(box_triangles[0]);
    emit("three-uses-of-edge", &box_points, &duplicates, tolerance);
    let mut absent = box_triangles;
    absent[0][1] = 500;
    emit("missing-vertex", &box_points, &absent, tolerance);
    let mut soup = Vec::new();
    let mut soup_faces = Vec::new();
    for (i, t) in box_triangles.iter().enumerate() {
        let offset = soup.len() as u32;
        soup.extend(t.map(|index| {
            let [x,y,z] = box_points[index as usize];
            [x + if i % 2 == 0 { 1e-8 } else { 0. }, y,z]
        }));
        soup_faces.push([offset,offset+1,offset+2]);
    }
    emit("exploded-box-weld", &soup, &soup_faces, tolerance);

    let tetra = [[0.,0.,0.],[4.,0.,0.],[0.,4.,0.],[0.,0.,4.],[2.,0.,0.]];
    let faces = [[0,2,1],[0,4,3],[4,1,3],[1,2,3],[2,0,3],[0,1,4]];
    emit("collinear-sliver-preserves-junction", &tetra, &faces, tolerance);
    emit("collinear-only", &tetra, &[[0,1,4]], tolerance);
    emit("empty-surface", &[], &[], tolerance);
    emit("invalid-tolerance", &box_points, &box_triangles, f64::NAN);
    emit("too-many-facets", &[], &vec![[0,1,2]; 50_001], tolerance);
    emit("too-many-positions", &vec![[0.; 3]; 150_001], &[], tolerance);
    let mut positions = box_points.to_vec();
    positions.push([1e15,0.,0.]);
    emit("outside-coordinate-budget", &positions, &box_triangles, tolerance);
}
