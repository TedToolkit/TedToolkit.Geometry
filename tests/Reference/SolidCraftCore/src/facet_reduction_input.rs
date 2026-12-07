// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures SolidCore mesh reduction's no-collapse input contract.

use serde_json::{Value, json};
use solidcore::mesh_reduce::reduce_mesh;

type Point = [f64; 3];
type Triangle = [u32; 3];

fn number(value: f64) -> Value {
    if value.is_nan() { json!("NaN") } else { json!(value) }
}

fn emit(key: &str, points: &[Point], triangles: &[Triangle], normals: Option<&[Point]>) {
    let indices = triangles.iter().flatten().copied().collect::<Vec<_>>();
    let result = match reduce_mesh(points,&indices,normals,triangles.len()) {
        Ok(mesh) => json!({"positions":mesh.positions,"indices":mesh.indices,"closed":mesh.closed,
            "duplicates":mesh.removed_duplicate_triangles,"normals":mesh.corner_normals}),
        Err(error) => {
            let message = error.to_string();
            let reason = [
                ("non-finite position","NonfinitePosition"),("invalid corner normals","InvalidCornerNormals"),
                ("invalid triangle indices","InvalidTriangle"),("oppositely wound duplicate","OppositeDuplicate"),
                ("conflicting corner normals","DuplicateCornerNormals"),("non-manifold","NonManifold"),
            ].into_iter().find(|&(fragment,_)| message.contains(fragment)).map(|(_,reason)| reason).unwrap_or("Other");
            json!({"reason":reason,"error":message})
        }
    };
    let points = points.iter().map(|p| p.map(number)).collect::<Vec<_>>();
    let normals = normals.map(|n| n.iter().map(|p| p.map(number)).collect::<Vec<_>>());
    println!("record\t{key}\t{}",json!({"points":points,"triangles":triangles,"normals":normals,"result":result}));
}

fn main() {
    let points = [[123.,456.,789.],[1.,0.,0.],[0.,0.,0.],[1.,1.,0.],[0.,1.,0.],[0.,0.,1.]];
    let quad = [[2,1,3],[2,3,4]];
    emit("open-quad-unused-vertices",&points,&quad,None);
    emit("empty-facets",&points,&[],None);
    let repeated = [[2,1,3],[2,3,4],[1,3,2]];
    emit("cyclic-duplicate",&points,&repeated,None);
    emit("opposite-duplicate",&points,&[[2,1,3],[2,3,1]],None);
    let attributes = [[1.,0.,1.],[0.,1.,1.],[0.,0.,1.],[0.,0.,1.],[0.,0.,1.],[0.,0.,1.],
        [0.,1.,1.],[0.,0.,1.],[1.,0.,1.]];
    emit("matching-duplicate-attributes",&points,&repeated,Some(&attributes));
    let mut conflict = attributes;
    conflict[6][1] *= 2.;
    emit("conflicting-duplicate-attributes",&points,&repeated,Some(&conflict));
    emit("missing-attribute",&points,&quad,Some(&attributes[..5]));
    let mut bad_normals = attributes;
    bad_normals[0][1] = f64::NAN;
    emit("nonfinite-attribute",&points,&quad,Some(&bad_normals[..6]));
    let mut invalid_points = points;
    invalid_points[0][0] = f64::NAN;
    emit("nonfinite-unused-vertex",&invalid_points,&quad,None);
    emit("missing-vertex",&points,&[[2,1,6]],None);
    emit("repeated-corner",&points,&[[2,1,2]],None);
    emit("same-winding-edge",&points,&[[2,1,3],[2,1,4]],None);
    emit("three-uses-of-edge",&points,&[[2,1,3],[1,2,4],[2,1,5]],None);
    let tetra = [[0.,0.,0.],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.],[0.,0.,-1.]];
    let triangles = [[0,2,1],[0,1,3],[1,2,3],[2,0,3]];
    emit("closed-tetrahedron",&tetra,&triangles,None);
    let mut vertex_link = triangles.to_vec();
    vertex_link.extend([[0,4,5],[0,6,4],[4,6,5],[5,6,0]]);
    emit("two-shells-share-a-vertex",&tetra,&vertex_link,None);
}
