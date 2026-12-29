// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the fixed SolidCore reconstruction's record topology and volume.

use serde_json::json;
use solidcore_ops::{body::Body, mesh_fit::reconstruct_mesh};
use solidcore_record::{Vec3, brep::Loop};

type Point = [f64; 3];
type Triangle = [u32; 3];

const OCT_POINTS: [Point; 6] = [[1.,0.,0.],[0.,1.,0.],[-1.,0.,0.],[0.,-1.,0.],[0.,0.,1.],[0.,0.,-1.]];
const OCT_TRIANGLES: [Triangle; 8] = [[4,0,1],[4,1,2],[4,2,3],[4,3,0],[5,1,0],[5,2,1],[5,3,2],[5,0,3]];

fn emit(key: &str, positions: &[Point], triangles: &[Triangle], tolerance: f64) {
    let points: Vec<_> = positions.iter().map(|&[x,y,z]| Vec3::new(x,y,z)).collect();
    let result = match reconstruct_mesh(&points, triangles, tolerance) {
        Ok(output) => {
            let (body, _) = Body::from_record(&output.body, true).unwrap();
            let faces: Vec<_> = output.body.faces.iter().map(|face| face.loops.iter().map(|ring| match ring {
                Loop::Edges { edges } => edges.iter().map(|use_| {
                    let edge = &output.body.edges[use_.edge as usize];
                    let index = edge.vertices[usize::from(!use_.forward)];
                    output.body.vertices[index as usize].point
                }).collect::<Vec<_>>(),
                Loop::Vertex { vertex } => vec![output.body.vertices[*vertex as usize].point],
            }).collect::<Vec<_>>()).collect();
            let regions: Vec<_> = output.body.regions.iter().map(|r| json!([r.void, r.shells.len()])).collect();
            json!({"kind": format!("{:?}", output.kind), "volume": body.volume(1e-7).unwrap(),
                "vertices": output.body.vertices.len(), "edges": output.body.edges.len(), "shells": output.body.shells.len(),
                "faceRings": faces, "regions": regions})
        }
        Err(error) => json!({"error": error.to_string()}),
    };
    let observation = json!({"points": positions, "triangles": triangles, "tolerance": tolerance, "result": result});
    println!("record\t{key}\t{observation}");
}

fn append_oct(points: &mut Vec<Point>, triangles: &mut Vec<Triangle>, center: Point, size: f64, cavity: bool) {
    let start = points.len() as u32;
    points.extend(OCT_POINTS.map(|[x,y,z]| [center[0] + size*x, center[1] + size*y, center[2] + size*z]));
    triangles.extend(OCT_TRIANGLES.map(|[a,b,c]| if cavity { [a+start,c+start,b+start] } else { [a+start,b+start,c+start] }));
}

fn tapered_ring() -> (Vec<Point>, Vec<Triangle>) {
    let outer = [[-3.,-3.],[3.,-3.],[3.,3.],[-3.,3.]];
    let inner = [[-1.,-1.],[1.,-1.],[1.,1.],[-1.,1.]];
    let mut points = Vec::new();
    for top in [false, true] {
        for [x,y] in outer.into_iter().chain(inner) {
            points.push(if top { [x*1.25+0.5,y*1.25,3.] } else { [x,y,0.] });
        }
    }
    let mut triangles = Vec::new();
    for i in 0..4 {
        let j = (i + 1) % 4;
        triangles.extend([[i,j+4,j],[i,i+4,j+4],[i+8,j+8,j+12],[i+8,j+12,i+12],
            [i,j,j+8],[i,j+8,i+8],[i+4,j+12,j+4],[i+4,i+12,j+12]]);
    }
    (points, triangles)
}

fn main() {
    let tolerance = 0.05;
    emit("octahedron", &OCT_POINTS, &OCT_TRIANGLES, tolerance);
    emit("inward-octahedron", &OCT_POINTS, &OCT_TRIANGLES.map(|[a,b,c]| [a,c,b]), tolerance);
    let moved = OCT_POINTS.map(|[x,y,z]| [1e6 + 2.*x + 0.25*y, -2e6 + 3.*y, 3e6 + 4.*z]);
    emit("translated-skew-octahedron", &moved, &OCT_TRIANGLES, tolerance);

    let (mut points, mut triangles) = (Vec::new(), Vec::new());
    append_oct(&mut points, &mut triangles, [0.,0.,0.], 4., false);
    append_oct(&mut points, &mut triangles, [0.,0.,0.], 1., true);
    emit("octahedral-cavity", &points, &triangles, tolerance);
    append_oct(&mut points, &mut triangles, [12.,3.,0.], 2., false);
    emit("cavity-and-detached-material", &points, &triangles, tolerance);
    let (mut points, mut triangles) = (Vec::new(), Vec::new());
    append_oct(&mut points, &mut triangles, [0.,0.,0.], 3., false);
    append_oct(&mut points, &mut triangles, [10.,0.,0.], 2., false);
    append_oct(&mut points, &mut triangles, [20.,0.,0.], 1., true);
    emit("cavity-without-owner", &points, &triangles, tolerance);

    let (ring, faces) = tapered_ring();
    emit("tapered-ring", &ring, &faces, tolerance);
    let tetra = [[0.,0.,0.],[4.,0.,0.],[0.,4.,0.],[0.,0.,4.],[2.,0.,0.]];
    let split = [[0,2,1],[0,4,3],[4,1,3],[1,2,3],[2,0,3],[0,1,4]];
    emit("collinear-subdivision", &tetra, &split, tolerance);
    let squared = [[0.,0.,0.],[2.,0.,0.],[2.,3.,0.],[0.,3.,0.],[0.,0.,4.],[2.,0.,4.],[2.,3.,4.],[0.,3.,4.]];
    let box_faces = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],
        [1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
    emit("box", &squared, &box_faces, tolerance);
    emit("open-octahedron", &OCT_POINTS, &OCT_TRIANGLES[..7], tolerance);
    let flat = [[0.,0.,0.],[2.,0.,0.],[1.,1.,0.],[0.25,0.2,0.]];
    emit("closed-zero-volume", &flat, &[[0,2,1],[0,1,3],[1,2,3],[2,0,3]], tolerance);
}
