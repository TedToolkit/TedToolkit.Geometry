// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::{facing_trough, gap_wedge as g, keep_edge as k};
use std::f64::consts::FRAC_1_SQRT_2;

const O: [f64; 3] = [0.; 3];
const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const Z: [f64; 3] = [0., 0., 1.];

fn emit(key: &str, numbers: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for number in numbers {
        print!("\t{number:.17e}");
    }
    println!();
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn wedges() {
    let h = FRAC_1_SQRT_2;
    let a = ([0.,0.,9.],[10.,0.,9.]);
    let b = ([0.,1.,10.],[10.,1.,10.]);
    let planes = [(0,[0.,-1.,0.],0.), (1,Z,10.), (2,[-1.,0.,0.],0.), (3,X,10.)];
    let flat = g::GapFace::Plane { n: [0.,-h,h] };
    let convex = g::GapFace::Cylinder { o:[0.,1.,9.],a:X,r:1.,convex:true };
    let concave = g::GapFace::Cylinder { o:[0.,1.,9.],a:X,r:1.,convex:false };
    let duplicate = [planes[0],planes[1],planes[2],planes[3], (4,[0.,-1.,0.],0.)];
    let same_id = [planes[0],(0,Z,10.),planes[2],planes[3]];
    let tangent = [planes[0],planes[1],planes[2],planes[3], (5,X,5.)];
    for (key, edges, face, supports, tol) in [
        ("wedge-chamfer",[a,b],flat,&planes[..],1e-9),
        ("wedge-inward",[a,b],g::GapFace::Plane { n:[0.,h,-h] },&planes,1e-9),
        ("wedge-convex",[a,b],convex,&planes,1e-9),
        ("wedge-concave",[a,b],concave,&planes,1e-9),
        ("wedge-reversed",[a,(b.1,b.0)],convex,&planes,1e-9),
        ("wedge-skew",[a,(b.0,[10.,2.,10.])],flat,&planes,1e-9),
        ("wedge-coincident",[a,a],flat,&planes,1e-9),
        ("wedge-zero",[(a.0,a.0),b],flat,&planes,1e-9),
        ("wedge-duplicate",[a,b],flat,&duplicate,1e-9),
        ("wedge-one-face",[a,b],flat,&same_id,1e-9),
        ("wedge-plane-through-middle",[a,b],flat,&tangent,1e-9),
        ("wedge-no-wall",[a,b],flat,&planes[1..],1e-9),
        ("wedge-tilted-cylinder",[a,b],g::GapFace::Cylinder { o:[0.,1.,9.],a:Y,r:1.,convex:true },&planes,1e-9),
        ("wedge-undefined",[a,b],g::GapFace::Plane { n:X },&planes,1e-9),
        ("wedge-bad-tolerance",[a,b],flat,&planes,f64::NAN),
    ] {
        if let Some(result) = g::wedge(edges,face,supports,tol) {
            let mut row = vec![1.,flag(result.add)];
            row.extend(result.middle);
            row.push(flag(result.segment.is_some()));
            row.extend(result.segment.into_iter().flatten());
            for ((normal,offset),face) in result.sides.into_iter().zip(result.faces) {
                row.extend(normal);
                row.extend([offset,face.map_or(-1.,|i| i as f64)]);
            }
            emit(key,row);
        } else {
            emit(key,[0.]);
        }
    }
}

fn troughs() {
    let o = [30.,20.,0.];
    let near = [30.+10.*FRAC_1_SQRT_2,20.+10.*FRAC_1_SQRT_2,0.];
    let bounds = ([-10.,22.,0.],[60.,28.,4.]);
    let axis = [0.,0.,2.];
    for (key, axis, radius, near, travel, hi) in [
        ("trough-facing",axis,10.,near,[3.,0.,0.],bounds.1),
        ("trough-opposite",axis,10.,near,[-1.,0.,0.],bounds.1),
        ("trough-reverse-axis",[0.,0.,-3.],10.,near,[3.,0.,-5.],bounds.1),
        ("trough-tilt",[0.,3.,4.],7.,[35.,22.4,-1.8],[2.,1.5,2.],bounds.1),
        ("trough-axial",axis,10.,near,Z,bounds.1),
        ("trough-edge",axis,10.,[30.,30.,0.],X,bounds.1),
        ("trough-axis-pick",axis,10.,o,X,bounds.1),
        ("trough-zero-axis",O,10.,near,X,bounds.1),
        ("trough-zero-radius",axis,0.,near,X,bounds.1),
        ("trough-invalid-box",axis,10.,near,X,[f64::INFINITY,0.,0.]),
    ] {
        if let Some(t) = facing_trough::facing_trough(o,axis,radius,near,travel,bounds.0,hi) {
            emit(key,[1.].into_iter().chain(t.origin).chain(t.x).chain(t.y).chain([t.radius,t.start,t.sweep,t.reach])
                .chain(t.wing_top).chain(t.top).chain(t.bottom).chain(t.wing_bottom));
        } else {
            emit(key,[0.]);
        }
    }
}

fn keep_edge() {
    for (key, length, wx, wy, r) in [
        ("keep-square",1.,0.,1.,2.), ("keep-lean",1.6,0.6,0.8,2.),
        ("keep-obstructed",4.5,0.6,0.8,2.), ("keep-diameter",4.,0.,1.,2.),
        ("keep-too-high",5.,0.,1.,2.), ("keep-height-zero",0.,0.,1.,2.),
        ("keep-invalid",f64::NAN,0.6,0.8,2.),
    ] {
        if let Some(s) = k::round_section(length,wx,wy,r) {
            emit(key,[1.,s.h,s.tx,s.c,s.cx,s.theta,flag(k::arc_clears_wall(&s,wx,wy,r,1e-9))]);
        } else {
            emit(key,[0.]);
        }
    }
    for (key, d, n) in [("wall-square",Z,X),("wall-lean",[0.6,0.,0.8],X),
        ("wall-down",[0.,0.,-1.],X),("wall-convex",Z,[-1.,0.,0.])] {
        if let Some((x,y)) = k::wall_frame(X,d,Z,n) {
            emit(key,[1.,x,y,k::wall_height(O,[0.9,2.,1.2],d,y)]);
        } else {
            emit(key,[0.]);
        }
    }
    for (key, last) in [("top-parallel",[1.2,8.,1.6]),("top-lean",[1.8,8.,2.4]),("top-point",[1.2,0.,1.6])] {
        if let Some(t) = k::top_edge(O,[1.2,0.,1.6],last,[0.6,0.,0.8],Y) {
            emit(key,[1.,t.length,t.level,flag(t.parallel)]);
        } else {
            emit(key,[0.]);
        }
    }
    let span = |a,b,d| { let (lo,hi) = k::prism_span(a,b,X,Z,d,2.,3.); [lo,hi] };
    emit("prism-forward",span(O,[0.,10.,0.],Y));
    emit("prism-backward",span([0.,10.,0.],O,[0.,-1.,0.]));
    emit("ends",[Y,X,[0.,0.6,0.8]].map(|n| match k::plane_end(n,Z,Y) {
        k::EndKind::Square => 0., k::EndKind::Upright=>1., k::EndKind::Tilted=>2.
    }).into_iter().chain([flag(k::cylinder_is_upright(X,Y,Z)),flag(k::cylinder_is_upright(X,Z,Z))]));
    emit("unit-between",k::unit_between([1.,2.,3.],[1.,5.,7.]).unwrap());
    emit("unit-coincident",[flag(k::unit_between(O,O).is_none())]);
}

fn main() {
    wedges();
    troughs();
    keep_edge();
}
