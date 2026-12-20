// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts phase_shifted_stepped_cylinder and the corresponding tests in mesh_reconstruction/tests.rs.

use serde_json::json;
use solidcore_ops::{body::Body, mesh_fit::reconstruct_mesh};
use solidcore_record::{Vec3, brep::Surface};

type Point = [f64; 3];
type Triangle = [u32; 3];

fn sample(layers: &[(f64, f64, f64)]) -> (Vec<Point>, Vec<Triangle>) {
    let n = 96u32;
    let mut points = Vec::new();
    let mut triangles = Vec::new();
    for &(radius, z, phase) in layers {
        for i in 0..n {
            let angle = (f64::from(i) + phase) * std::f64::consts::TAU / f64::from(n);
            points.push([f64::from((radius * angle.cos()) as f32), f64::from((radius * angle.sin()) as f32), z]);
        }
    }
    for layer in 0..layers.len() as u32 - 1 {
        for i in 0..n {
            let j = (i+1)%n;
            let (a,b,c,d) = (layer*n+i,layer*n+j,(layer+1)*n+j,(layer+1)*n+i);
            triangles.extend([[a,b,c],[a,c,d]]);
        }
    }
    let base = points.len() as u32;
    points.push([0.,0.,layers[0].1]);
    points.push([0.,0.,layers[layers.len()-1].1]);
    let top = (layers.len() as u32 - 1)*n;
    for i in 0..n {
        let j = (i+1)%n;
        triangles.extend([[base,j,i],[base+1,top+i,top+j]]);
    }
    (points, triangles)
}

fn emit(key: &str, positions: &[Point], triangles: &[Triangle]) {
    let tolerance = 0.05;
    let source: Vec<_> = positions.iter().map(|&[x,y,z]| Vec3::new(x,y,z)).collect();
    let result = match reconstruct_mesh(&source, triangles, tolerance) {
        Ok(output) => {
            let (body, _) = Body::from_record(&output.body, true).unwrap();
            let mut radii: Vec<_> = output.body.faces.iter().filter_map(|face| match &face.surface {
                Surface::Cylinder { radius, .. } => Some(*radius),
                _ => None,
            }).collect();
            radii.sort_by(f64::total_cmp);
            json!({"kind": format!("{:?}", output.kind), "volume": body.volume(1e-7).unwrap(), "cylinderRadii": radii})
        }
        Err(error) => json!({"error": error.to_string()}),
    };
    let observation = json!({"points": positions, "triangles": triangles, "tolerance": tolerance, "result": result});
    println!("record\t{key}\t{observation}");
}

fn main() {
    let (points, triangles) = sample(&[(12.,0.,0.),(12.,4.,0.3)]);
    emit("straight-different-phases", &points, &triangles);
    let (points, triangles) = sample(&[(12.,0.,0.),(12.,4.,0.3),(8.,4.,0.7),(8.,9.,0.1)]);
    emit("stepped-different-phases", &points, &triangles);
    let (s, c) = 0.43f64.sin_cos();
    let rotated: Vec<_> = points.iter().map(|&[x,y,z]| {
        [f64::from((c*x+s*z+13.) as f32), f64::from((y-9.) as f32), f64::from((-s*x+c*z+7.) as f32)]
    }).collect();
    emit("tilted-float-input", &rotated, &triangles);
    let mut damaged = points;
    damaged[0][0] += 0.4;
    emit("damage-outside-tolerance", &damaged, &triangles);
}
