// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Vec3, eval::hole_stacks as k};
use solidcore_ops::{BooleanOp, boolean::boolean, make_box, make_cone, make_cylinder};
use solidcore_ops::hole_stacks as ops;
use solidcore_record::{Vec3 as R, brep::{Brep, Curve, Curve2, Edge, Face, Frame, Loop, OrientedEdge, OrientedFace, Shell}};
use std::f64::consts::{FRAC_PI_2, PI};

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn vec(v: Vec3) -> [f64; 3] { [v.x, v.y, v.z] }
fn rv(v: R) -> [f64; 3] { [v.x, v.y, v.z] }

fn slot(values: &mut Vec<f64>, shape: Option<(f64, [f64; 3])>) {
    if let Some((length, mut dir)) = shape {
        if dir.into_iter().find(|d| d.abs() > 1e-12).is_some_and(|d| d < 0.) {
            dir = dir.map(|d| -d);
        }
        values.extend([1., length]);
        values.extend(dir);
    } else {
        values.push(0.);
    }
}

fn read_arrangement(key: &str, bodies: &[&[k::Bore]], touching: f64, axis_tolerance: f64) {
    let Ok(result) = k::stacks(bodies, &k::Options { touching, axis_tolerance }) else {
        emit(key, [-1.]);
        return;
    };
    let mut values = vec![result.stacks.len() as f64, result.lone.len() as f64];
    for s in result.stacks {
        values.extend(vec(s.axis));
        values.extend(vec(s.start));
        values.extend(vec(s.end));
        values.extend([s.grip, s.layers.len() as f64]);
        for l in s.layers {
            values.extend([l.body as f64, l.d, l.t[0], l.t[1], l.bore as f64]);
            slot(&mut values, l.slot.map(|s| (s.length, vec(s.along))));
        }
    }
    for b in result.lone {
        values.extend([b.body as f64, b.d, b.depth]);
        values.extend(vec(b.at));
        values.extend(vec(b.axis));
        slot(&mut values, b.slot.map(|s| (s.length, vec(s.along))));
    }
    emit(key, values);
}

fn read_records(key: &str, records: &[&Brep], options: &ops::Options) {
    let s = ops::hole_stacks(records, options).unwrap();
    let mut values = vec![s.stacks.len() as f64, s.lone.len() as f64];
    for s in s.stacks {
        values.extend(rv(s.axis));
        values.extend(rv(s.start));
        values.extend(rv(s.end));
        values.extend([s.grip, s.layers.len() as f64]);
        for l in s.layers {
            values.extend([l.body as f64, l.d, l.t[0], l.t[1]]);
            slot(&mut values, l.slot.map(|s| (s.length, rv(s.along))));
        }
    }
    for b in s.lone {
        values.extend([b.body as f64, b.d, b.depth]);
        values.extend(rv(b.at));
        values.extend(rv(b.axis));
        slot(&mut values, b.slot.map(|s| (s.length, rv(s.along))));
    }
    emit(key, values);
}

fn hole(x: f64, y: f64, z: f64, lo: f64, hi: f64, d: f64) -> k::Bore {
    k::Bore { point: Vec3::new(x,y,z), axis: Vec3::Z, d, t: [lo,hi], slot: None }
}

fn obround(x: f64, y: f64, z: f64, depth: f64, along: Vec3) -> k::Bore {
    k::Bore { slot: Some(k::Slot { length: 12., along }), ..hole(x,y,z,0.,depth,6.) }
}

fn arrangement_cases() {
    let run = |key, bodies: &[&[k::Bore]]| read_arrangement(key, bodies, 0.05, 0.1);
    run("arr-empty", &[]);
    let a = hole(20.,15.,0.,0.,2.,5.2);
    let b = hole(20.,15.,2.,0.,3.,5.2);
    let c = k::Bore { axis: -Vec3::Z, t: [-2.,0.], ..hole(20.,15.,5.,0.,2.,5.2) };
    run("arr-coaxial", &[&[a], &[b], &[c]]);
    let lower = hole(0.,0.,0.,0.,2.,5.);
    let upper = hole(0.2,0.,2.,0.,2.,5.);
    run("arr-offset", &[&[lower.clone()], &[upper.clone()]]);
    read_arrangement("arr-offset-wide", &[&[lower.clone()], &[upper]], 0.05, 0.3);
    let far = hole(0.,0.,3.,0.,2.,5.);
    run("arr-gap", &[&[lower.clone()], &[far.clone()]]);
    read_arrangement("arr-gap-wide", &[&[lower.clone()], &[far]], 1., 0.1);
    run("arr-counterbore", &[
        &[hole(0.,0.,0.,0.,0.8,5.), hole(0.,0.,0.8,0.,1.2,9.)], &[hole(0.,0.,2.,0.,2.,5.5)]]);
    run("arr-two-stacks", &[
        &[lower.clone(),hole(0.,0.,10.,0.,2.,5.)], &[hole(0.,0.,2.,0.,2.,5.),hole(0.,0.,12.,0.,2.,5.)]]);
    run("arr-clevis", &[
        &[lower,hole(0.,0.,4.,0.,2.,5.)], &[hole(0.,0.,2.,0.,2.,5.5)]]);
    run("arr-round-slot", &[&[obround(20.,15.,0.,3.,Vec3::Y)], &[hole(20.,17.,3.,0.,2.,6.)]]);
    run("arr-slot-shared", &[&[obround(10.,10.,0.,3.,Vec3::X)], &[obround(11.,10.,0.,3.,Vec3::X)]]);
    let chain = [0.,5.,10.,15.].map(|x| obround(x,10.,0.,3.,Vec3::X));
    run("arr-slot-chain", &[&chain,&chain]);
    run("arr-slot-far-round", &[
        &[obround(0.,10.,0.,2.,Vec3::X),hole(0.,9.94,100.,0.,2.,6.)], &[obround(0.,10.09,2.,2.,Vec3::X)]]);
    let dense = (0..2000).map(|i| hole(0.,0.,f64::from(i),0.,0.1,5.)).collect::<Vec<_>>();
    let neighbor = (0..2000).map(|i| hole(0.1,0.,f64::from(i),0.,0.1,5.)).collect::<Vec<_>>();
    run("arr-comparison-limit", &[&dense,&neighbor]);
}

fn plate(z0: f64, z1: f64, x: f64, radius: f64) -> Brep {
    let (base, length) = (z0 - 1., z1 - z0 + 2.);
    let stock = make_box([-12.,-12.,z0],[24.,24.,z1-z0]).unwrap();
    let cut = make_cylinder([x,0.,base],radius,length).unwrap();
    boolean(stock,cut,BooleanOp::Subtract).unwrap().unwrap().to_record().unwrap().0
}

// An exact slot-wall fixture, using the two half cylinders directly so neither rim
// is split by the seam of a full cylinder used as a boolean tool.
fn half_walls(centers: [f64; 2]) -> Brep {
    let mut faces = Vec::new();
    let mut edges = Vec::new();
    let frame = |x,z| Frame { origin: [x,0.,z], x_axis: [1.,0.,0.], y_axis: [0.,1.,0.] };
    for (x, start) in [(centers[0], FRAC_PI_2), (centers[1], -FRAC_PI_2)] {
        let first = edges.len() as u32;
        let edge = |curve, interval| Edge { curve, nurbs: None, interval, vertices: [0,0], tolerance: 0., uses: vec![] };
        for y in [-3.,3.] {
            edges.push(edge(Curve::Line { start: [x,y,0.], end: [x,y,2.] }, [0.,1.]));
        }
        for z in [0.,2.] {
            edges.push(edge(Curve::Circle { frame: frame(x,z), radius: 3. }, [start,start+PI]));
        }
        let uv = |edge, lo, hi| OrientedEdge { edge, forward: true,
            pcurve: Curve2::Spline { knots: vec![0.,0.,1.,1.], points: vec![[0.,lo],[0.,hi]] } };
        faces.push(Face { surface: solidcore_record::brep::Surface::Cylinder { frame: frame(x,0.), radius: 3. },
            nurbs: None, domain: [[start * 3., (start + PI) * 3.],[0.,2.]],
            loops: vec![Loop::Edges { edges: vec![uv(first,0.,2.),uv(first+1,0.,2.),uv(first+2,0.,0.),uv(first+3,2.,2.)] }] });
    }
    Brep { version: solidcore_record::brep::VERSION, tolerance: 1e-5, regions: vec![],
        shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: false }, OrientedFace { face: 1, forward: false }], wires: vec![] }],
        faces, edges, vertices: vec![] }
}

fn record_cases() {
    let options = ops::Options { touching: 0.05, axis_tolerance: 0.1, slots: true, diameters: vec![] };
    let a = plate(0.,2.,0.,1.5);
    let b = plate(2.,5.,0.,2.5);
    let single = make_cylinder([0.;3],2.,3.).unwrap().to_record().unwrap().0;
    read_records("rec-boss", &[&single], &options);
    read_records("rec-round", &[&a], &options);
    read_records("rec-plates", &[&a,&b], &options);
    read_records("rec-diameter", &[&a,&b], &ops::Options { diameters: vec![(3.,3.)], ..options.clone() });
    let obround = half_walls([-3.,3.]);
    let round_on_slot = plate(2.,4.,2.,3.);
    read_records("rec-obround", &[&obround], &options);
    read_records("rec-round-obround", &[&obround,&round_on_slot], &options);
    read_records("rec-filter-slot", &[&obround,&round_on_slot], &ops::Options { slots: false, ..options.clone() });
    let split = half_walls([0.,0.]);
    read_records("rec-split-round", &[&split], &options);
    let mut bitten = half_walls([-3.,3.]);
    bitten.faces.truncate(1);
    read_records("rec-unpaired-wall", &[&bitten], &options);
    let mut large = a.clone();
    large.faces.resize(20_001, a.faces[0].clone());
    emit("rec-face-limit", [if ops::hole_stacks(&[&large],&options).is_err() { -1. } else { 0. }]);

    let stock = || make_box([-8.,-8.,0.],[16.,16.,5.]).unwrap();
    let capped = |top| make_cylinder([0.,0.,-1.],2.,top+1.).unwrap();
    for (key, main, cone) in [
        ("rec-countersink", capped(6.), make_cone([0.,0.,3.],2.,4.,3.).unwrap()),
        ("rec-drill-point", capped(3.), make_cone([0.,0.,3.],2.,0.,1.).unwrap()),
    ] {
        let first = boolean(stock(),main,BooleanOp::Subtract).unwrap().unwrap();
        let cavity = boolean(first,cone,BooleanOp::Subtract).unwrap().unwrap().to_record().unwrap().0;
        read_records(key, &[&cavity], &options);
    }
}

fn main() {
    arrangement_cases();
    record_cases();
}
