// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures certified planar and cylindrical supports from the pinned mesh reconstruction.

use serde_json::json;
use solidcore_ops::{body::Body, mesh_fit::reconstruct_mesh};
use solidcore_record::{Vec3, brep::Surface};

type Point = [f64; 3];
type Triangle = [u32; 3];

fn emit(key: &str, positions: &[Point], triangles: &[Triangle], tolerance: f64) {
    let points: Vec<_> = positions.iter().map(|&[x,y,z]| Vec3::new(x,y,z)).collect();
    let result = match reconstruct_mesh(&points, triangles, tolerance) {
        Ok(output) => {
            let (body, _) = Body::from_record(&output.body, true).unwrap();
            let mut radii: Vec<_> = output.body.faces.iter().filter_map(|face| match &face.surface {
                Surface::Cylinder { radius, .. } => Some(*radius),
                _ => None,
            }).collect();
            radii.sort_by(f64::total_cmp);
            let plane_count = output.body.faces.iter().filter(|face| {
                matches!(face.surface, Surface::Plane { .. } | Surface::PlaneThrough { .. })
            }).count();
            let solids = output.body.regions.iter().skip(1).filter(|region| !region.void).count();
            json!({"kind": format!("{:?}", output.kind), "volume": body.volume(1e-7).unwrap(),
                "planarFaces": plane_count, "cylinderRadii": radii, "solidCount": solids})
        }
        Err(error) => json!({"error": error.to_string()}),
    };
    let observation = json!({"points": positions, "triangles": triangles, "tolerance": tolerance, "result": result});
    println!("record\t{key}\t{observation}");
}

fn prism(profile: &[[f64; 2]], center: [f64; 2]) -> (Vec<Point>, Vec<Triangle>) {
    let n = profile.len() as u32;
    let mut points = Vec::new();
    for z in [0., 3.] {
        points.extend(profile.iter().map(|&[x,y]| [x,y,z]));
    }
    points.extend([[center[0],center[1],0.],[center[0],center[1],3.]]);
    let mut triangles = Vec::new();
    for i in 0..n {
        let j = (i+1)%n;
        triangles.extend([[2*n,j,i],[2*n+1,n+i,n+j],[i,j,n+j],[i,n+j,n+i]]);
    }
    (points, triangles)
}

fn circular_ring(n: u32) -> (Vec<Point>, Vec<Triangle>) {
    let mut points = Vec::new();
    for z in [0., 3.] {
        for radius in [2., 0.9] {
            points.extend((0..n).map(|j| {
                let angle = std::f64::consts::TAU * f64::from(j)/f64::from(n);
                [radius*angle.cos(), radius*angle.sin(), z]
            }));
        }
    }
    let mut triangles = Vec::new();
    for i in 0..n {
        let j = (i+1)%n;
        triangles.extend([[i,j+n,j],[i,i+n,j+n],[i+2*n,j+2*n,j+3*n],[i+2*n,j+3*n,i+3*n],
            [i,j,j+2*n],[i,j+2*n,i+2*n],[i+n,j+3*n,j+n],[i+n,i+3*n,j+3*n]]);
    }
    (points, triangles)
}

fn main() {
    let oval = |count: u32| (0..count).map(|i| {
        let angle = std::f64::consts::TAU * f64::from(i)/f64::from(count);
        [2.*angle.cos(), 2.*angle.sin()]
    }).collect::<Vec<_>>();
    let (points, triangles) = prism(&oval(32), [0.,0.]);
    emit("fine-cylinder", &points, &triangles, 0.05);
    emit("fine-cylinder-strict-sagitta", &points, &triangles, 0.005);
    let (points, triangles) = prism(&oval(8), [0.,0.]);
    emit("coarse-octagon", &points, &triangles, 0.5);
    let rounded: Vec<_> = (0..=16).map(|i| {
        let angle = std::f64::consts::PI * f64::from(i)/16.;
        [angle.cos(), angle.sin()]
    }).collect();
    let (points, triangles) = prism(&rounded, [0.,0.35]);
    emit("half-round", &points, &triangles, 0.05);
    let (points, triangles) = circular_ring(24);
    emit("hollow-cylinder", &points, &triangles, 0.05);
    let rotated: Vec<_> = points.iter().map(|&[x,y,z]| [3.+z, -2.+x, 5.+y]).collect();
    emit("relocated-hollow-cylinder", &rotated, &triangles, 0.05);
    let taper: Vec<_> = points.iter().map(|&[x,y,z]| [x*(1.+z*0.15), y*(1.+z*0.15), z]).collect();
    emit("incompatible-caps", &taper, &triangles, 0.05);
    let (mut points, mut triangles) = prism(&[[-2.,-1.],[2.,-1.],[2.,1.],[-2.,1.]], [0.,0.]);
    emit("rectangular-prism", &points, &triangles, 0.05);
    let offset = points.len() as u32;
    let (extra_points, extra_triangles) = prism(&[[4.,-1.],[5.,-1.],[5.,1.],[4.,1.]], [4.5,0.]);
    points.extend(extra_points);
    triangles.extend(extra_triangles.into_iter().map(|tri| tri.map(|v| v+offset)));
    emit("detached-matching-prisms", &points, &triangles, 0.05);
}
