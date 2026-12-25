// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the double-bore source meshes in SolidCore mesh_reconstruction/tests.rs.

use std::{collections::HashMap, f64::consts::{FRAC_PI_2, PI, TAU}};
use serde_json::json;
use solidcore_ops::{body::Body, mesh_fit::reconstruct_mesh};
use solidcore_record::{Vec3, brep::Surface};
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};

type Point = [f64; 3];
type Triangle = [u32; 3];
type Mesh = (Vec<Point>, Vec<Triangle>);

fn patch(mesh: &mut Mesh, outlines: &[Vec<[f64; 2]>], embed: impl Fn([f64; 2]) -> Point) {
    let mut cdt = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
    let mut known = HashMap::new();
    for outline in outlines {
        let mut ring = Vec::new();
        for &[x,y] in outline {
            let handle = cdt.insert(Point2::new(x,y)).unwrap();
            known.entry(handle).or_insert_with(|| {
                let i = mesh.0.len() as u32;
                mesh.0.push(embed([x,y]));
                i
            });
            ring.push(handle);
        }
        for (&a,&b) in ring.iter().zip(ring.iter().cycle().skip(1)).take(ring.len()) {
            if a != b && !cdt.exists_constraint(a,b) {
                assert!(cdt.can_add_constraint(a,b));
                cdt.add_constraint(a,b);
            }
        }
    }
    for face in cdt.inner_faces() {
        let center = face.center();
        let inside = outlines.iter().fold(false, |previous, ring| {
            previous ^ ring.iter().zip(ring.iter().cycle().skip(1)).take(ring.len())
                .fold(false, |inside, (&[a,b],&[c,d])| {
                    inside ^ ((b > center.y) != (d > center.y) && center.x < a + (c-a)*(center.y-b)/(d-b))
                })
        });
        if inside {
            mesh.1.push(face.vertices().map(|v| known[&v.fix()]));
        }
    }
}

fn rectangle(width: f64, height: f64) -> Vec<[f64; 2]> {
    vec![[0.,0.],[width,0.],[width,height],[0.,height]]
}

fn bored_block(crossing: bool, depth: f64, height: f64) -> Mesh {
    let (big, small) = (5_f64,4_f64);
    let (zx, zy) = if crossing { (height/2.,height/2.) } else { (8.,22.) };
    let on_x = |[s,x]: [f64; 2]| [x,depth/2.+big*(s/big).cos(),zx+big*(s/big).sin()];
    let mut sections = (0..=192).map(|i| {
        let angle = f64::from(i)*TAU/192.;
        let across = big*angle.sin();
        let width = (crossing && across.abs() < small).then(|| (small*small-across*across).sqrt());
        (angle,width)
    }).collect::<Vec<_>>();
    if crossing {
        let tip = (small/big).asin();
        sections.extend([tip,PI-tip,PI+tip,TAU-tip].map(|a| (a,Some(0.))));
        sections.sort_by(|a,b| a.0.total_cmp(&b.0));
    }
    let mut mesh = (Vec::new(),Vec::new());
    for faces in sections.windows(2) {
        let [(a,wa),(b,wb)] = faces else { unreachable!() };
        let (a,b) = (a*big,b*big);
        if let (Some(wa),Some(wb)) = (wa,wb) {
            patch(&mut mesh, &[vec![[a,0.],[b,0.],[b,30.-wb],[a,30.-wa]]], on_x);
            patch(&mut mesh, &[vec![[a,30.+wa],[b,30.+wb],[b,60.],[a,60.]]], on_x);
        } else {
            let mut ring = vec![[a,0.],[b,0.]];
            ring.extend(wb.map(|_| [b,30.]));
            ring.extend([[b,60.],[a,60.]]);
            ring.extend(wa.map(|_| [a,30.]));
            patch(&mut mesh, &[ring], on_x);
        }
    }
    for x in [0.,60.] {
        let ring = sections.iter().skip(1).map(|&(angle,_)| {
            let [_,y,z] = on_x([big*angle,x]);
            [y,z]
        }).collect();
        patch(&mut mesh, &[rectangle(depth,height),ring], |[y,z]| [x,y,z]);
    }
    let mut walls = Vec::new();
    if crossing {
        for (near,end) in [(0.,depth),(PI,0.)] {
            let mut opening = sections.iter().skip(1).filter_map(|&(angle,width)| {
                let turn = (angle-near+PI).rem_euclid(TAU)-PI;
                width.filter(|_| turn.abs() < FRAC_PI_2).map(|width| (turn,angle,width))
            }).collect::<Vec<_>>();
            opening.sort_by(|a,b| a.0.total_cmp(&b.0));
            let mut rim = opening.iter().map(|&(_,angle,width)| on_x([angle*big,30.-width])).collect::<Vec<_>>();
            rim.extend(opening.iter().rev().filter(|&&(_,_,width)| width > 0.)
                .map(|&(_,angle,width)| on_x([angle*big,30.+width])));
            walls.push((rim,end,None));
        }
    } else {
        let rim = (0..96).map(|i| {
            let angle = f64::from(i)*TAU/96.;
            [30.+small*angle.cos(),0.,zy+small*angle.sin()]
        }).collect();
        walls.push((rim,depth,Some(0.)));
    }
    for (rim,end,start) in walls {
        let first = mesh.0.len() as u32;
        let n = rim.len() as u32;
        mesh.0.extend(rim.iter().copied());
        mesh.0.extend(rim.iter().map(|&[x,_,z]| [x,end,z]));
        for i in 0..n {
            let j = (i+1)%n;
            mesh.1.extend([[first+i,first+j,first+n+j],[first+i,first+n+j,first+n+i]]);
        }
        for y in std::iter::once(end).chain(start) {
            let hole = rim.iter().map(|&[x,_,z]| [x,z]).collect();
            patch(&mut mesh, &[rectangle(60.,height),hole], |[x,z]| [x,y,z]);
        }
    }
    for z in [0.,height] {
        patch(&mut mesh, &[rectangle(60.,depth)], |[x,y]| [x,y,z]);
    }
    mesh
}

fn emit(key: &str, mesh: &Mesh) {
    let tolerance = 0.05;
    let points = mesh.0.iter().map(|&[x,y,z]| Vec3::new(x,y,z)).collect::<Vec<_>>();
    let result = match reconstruct_mesh(&points, &mesh.1, tolerance) {
        Ok(output) => {
            let (body, _) = Body::from_record(&output.body, true).unwrap();
            let mut radii = output.body.faces.iter().filter_map(|face| match &face.surface {
                Surface::Cylinder { radius, .. } => Some(*radius),
                _ => None,
            }).collect::<Vec<_>>();
            radii.sort_by(f64::total_cmp);
            json!({"kind":format!("{:?}",output.kind),"volume":body.volume(1e-7).unwrap(),"cylinderRadii":radii})
        }
        Err(error) => json!({"error":error.to_string()}),
    };
    println!("record\t{key}\t{}",json!({"points":mesh.0,"triangles":mesh.1,"tolerance":tolerance,"result":result}));
}

fn main() {
    let separate = bored_block(false,40.,30.);
    emit("separate-bore-axes",&separate);
    let crossing = bored_block(true,40.,30.);
    emit("xy-crossing-bores",&crossing);
    let mut float = crossing.clone();
    for p in &mut float.0 {
        *p = p.map(|value| f64::from(value as f32));
    }
    emit("xy-crossing-binary32",&float);
    let mut rotated = bored_block(true,30.,40.);
    for p in &mut rotated.0 {
        p.swap(1,2);
    }
    emit("xz-crossing-bores",&rotated);
}
