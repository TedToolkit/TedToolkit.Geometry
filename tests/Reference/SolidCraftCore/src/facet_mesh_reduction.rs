// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures SolidCore's persistent source mesh reduction through the public Ops entry.

use serde_json::json;
use solidcore_ops::reduce_mesh;

type Point = [f64; 3];
type Triangle = [u32; 3];

fn emit(key: &str, points: &[Point], triangles: &[Triangle], normals: Option<&[Point]>, target: usize) {
    let indices = triangles.iter().flatten().copied().collect::<Vec<_>>();
    let result = match reduce_mesh(points,&indices,normals,target) {
        Ok(mesh) => json!({"positions":mesh.positions,"indices":mesh.indices,"closed":mesh.closed,"original":mesh.original_triangles,
            "duplicates":mesh.removed_duplicate_triangles,"count":mesh.reduced_triangles,"normals":mesh.corner_normals}),
        Err(error) => json!({"error":error.to_string()}),
    };
    println!("record\t{key}\t{}",json!({"points":points,"triangles":triangles,"normals":normals,"target":target,"result":result}));
}

fn grid(size: u32) -> (Vec<Point>,Vec<Triangle>) {
    let mut points = Vec::new();
    let mut faces = Vec::new();
    for y in 0..=size {
        for x in 0..=size {
            points.push([f64::from(x),f64::from(y),0.]);
        }
    }
    for y in 0..size {
        for x in 0..size {
            let a = y*(size+1)+x;
            let b = a+size+1;
            faces.extend([[a,a+1,b+1],[a,b+1,b]]);
        }
    }
    (points,faces)
}

fn main() {
    let (points,faces) = grid(4);
    emit("plane-grid", &points,&faces,None,14);
    emit("odd-target", &points,&faces,None,17);
    let translated = points.iter().map(|&[x,y,z]| [x+1099511627776.,y-1099511627776.,z+1099511627776.]).collect::<Vec<_>>();
    emit("translated-grid", &translated,&faces,None,14);
    let flat = faces.iter().flat_map(|t| t.iter()).map(|id| [0.,0.,f64::from(*id)+1.]).collect::<Vec<_>>();
    emit("retained-attributes", &points,&faces,Some(&flat),14);
    let mut seamed = flat;
    for (i, id) in faces.iter().flatten().copied().enumerate() {
        if id % 5 == 2 && i < 48 {
            seamed[i] = [0.,1.,1.];
        }
    }
    emit("protected-normal-seam", &points,&faces,Some(&seamed),14);
    let (mut points,mut faces) = (points,faces);
    let first = points.len() as u32;
    points.extend([[1.4,1.2,-1.],[1.4,1.2,1.],[1.4,2.8,0.]]);
    faces.push([first,first+1,first+2]);
    emit("existing-triangle-crossing", &points,&faces,None,15);
    let tetra = [[0.,0.,0.],[3.,0.,0.],[0.,4.,0.],[0.,0.,5.]];
    let inward = [[0,1,2],[0,3,1],[1,3,2],[2,3,0]];
    emit("inward-without-duplicates",&tetra,&inward,None,0);
    let repeated = [[0,1,2],[0,3,1],[1,3,2],[2,3,0],[1,2,0]];
    let normals = repeated.iter().flatten().map(|&v| [f64::from(v)+1.,2.,3.]).collect::<Vec<_>>();
    emit("inward-duplicate-normalization",&tetra,&repeated,Some(&normals),0);
    let line = [[0.,0.,0.],[4.,0.,0.],[9.,0.,0.]];
    emit("degenerate-triangle",&line,&[[0,1,2]],None,0);
}
