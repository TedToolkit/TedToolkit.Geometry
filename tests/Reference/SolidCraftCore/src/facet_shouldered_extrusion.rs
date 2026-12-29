// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures SolidCore's stepped extrusion acceptance and fitted boundaries.

use serde_json::json;
use solidcore_ops::{body::Body, mesh_fit::reconstruct_mesh};
use solidcore_record::{Vec3, brep::Surface};

type Point = [f64; 3];
type Triangle = [u32; 3];

fn stepped(profile: &[[f64; 2]], layers: &[(f64, f64, f64, f64)]) -> (Vec<Point>, Vec<Triangle>) {
    let mut points = Vec::new();
    let mut triangles = Vec::new();
    let n = profile.len() as u32;
    for &(factor, z, dx, dy) in layers {
        points.extend(profile.iter().map(|&[x,y]| [factor*x+dx,factor*y+dy,z]));
    }
    for layer in 0..layers.len() as u32 - 1 {
        for i in 0..n {
            let j = (i+1)%n;
            let (a,b,c,d) = (layer*n+i,layer*n+j,(layer+1)*n+j,(layer+1)*n+i);
            triangles.extend([[a,b,c],[a,c,d]]);
        }
    }
    let base = points.len() as u32;
    for &(factor, z, dx, dy) in [layers[0], layers[layers.len()-1]].iter() {
        assert!(factor > 0.);
        points.push([dx,dy,z]);
    }
    let top = (layers.len() as u32 - 1)*n;
    for i in 0..n {
        let j = (i+1)%n;
        triangles.extend([[base,j,i],[base+1,top+i,top+j]]);
    }
    (points, triangles)
}

fn emit(key: &str, positions: &[Point], triangles: &[Triangle], tolerance: f64) {
    let source: Vec<_> = positions.iter().map(|&[x,y,z]| Vec3::new(x,y,z)).collect();
    let result = match reconstruct_mesh(&source, triangles, tolerance) {
        Ok(output) => {
            let (body, _) = Body::from_record(&output.body, true).unwrap();
            let mut radii: Vec<_> = output.body.faces.iter().filter_map(|face| match &face.surface {
                Surface::Cylinder { radius, .. } => Some(*radius),
                _ => None,
            }).collect();
            radii.sort_by(f64::total_cmp);
            json!({"kind": format!("{:?}", output.kind), "volume": body.volume(1e-7).unwrap(),
                "faces": output.body.faces.len(), "cylinderRadii": radii})
        }
        Err(error) => json!({"error": error.to_string()}),
    };
    let observation = json!({"points": positions, "triangles": triangles, "tolerance": tolerance, "result": result});
    println!("record\t{key}\t{observation}");
}

fn main() {
    let square = [[-1.,-1.],[1.,-1.],[1.,1.],[-1.,1.]];
    let layers = [(3.,0.,0.,0.),(3.,2.,0.,0.),(2.,2.,0.,0.),(2.,5.,0.,0.)];
    let (points, triangles) = stepped(&square, &layers);
    emit("square-shoulder", &points, &triangles, 0.05);
    let shifted = points.iter().map(|&[x,y,z]| [2000.+z, -3000.+x, 4000.+y]).collect::<Vec<_>>();
    emit("relocated-square-shoulder", &shifted, &triangles, 0.05);
    let (points, triangles) = stepped(&square, &[(3.,0.,0.,0.),(3.,2.,0.,0.),(2.,2.,0.4,-0.2),
        (2.,5.,0.4,-0.2),(1.,5.,0.3,0.4),(1.,8.,0.3,0.4)]);
    emit("two-eccentric-shoulders", &points, &triangles, 0.05);
    let circle = (0..32).map(|i| {
        let angle = std::f64::consts::TAU * f64::from(i)/32.;
        [angle.cos(), angle.sin()]
    }).collect::<Vec<_>>();
    let (points, triangles) = stepped(&circle, &layers);
    emit("round-shoulder", &points, &triangles, 0.05);
    let (points, triangles) = stepped(&square, &[(3.,0.,0.,0.),(2.,5.,0.,0.)]);
    emit("taper-without-shoulder", &points, &triangles, 0.05);
    let (points, triangles) = stepped(&square, &layers);
    emit("open-shouldered-solid", &points, &triangles[..triangles.len()-1], 0.05);
}
