// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::parameter_line::{Error, basis_bezier, extract, restrict_row, split_basis};

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn code(error: Error) -> f64 {
    match error {
        Error::Invalid(_) => -1.,
        Error::Unsupported(_) => -2.,
        Error::TooLarge(_) => -3.,
    }
}

fn data(key: &str, result: Result<(Vec<f64>, Vec<[f64;4]>), Error>, budget: Option<usize>) {
    let remaining = budget.into_iter().map(|n| n as f64);
    match result {
        Ok((knots, controls)) => emit(key, [1.].into_iter().chain(remaining)
            .chain([knots.len() as f64, controls.len() as f64]).chain(knots).chain(controls.into_iter().flatten())),
        Err(error) => emit(key, [code(error)].into_iter().chain(remaining)),
    }
}

fn plane(u: f64, v: f64) -> [f64;4] { [u,v,u+v,1.] }

fn grid(u: usize, v: usize, mut point: impl FnMut(usize, usize) -> [f64;4]) -> Vec<[f64;4]> {
    let mut controls = Vec::new();
    for j in 0..v {
        for i in 0..u {
            controls.push(point(i,j));
        }
    }
    controls
}

fn basic() {
    let knot = vec![0.,0.,1.,1.];
    let knots = [knot.clone(),knot];
    let planar = grid(2,2, |i,j| plane(i as f64,j as f64));
    let negative = grid(2,2, |i,j| plane(i as f64,j as f64).map(|v| -v));
    let tiny = grid(2,2, |i,j| plane(i as f64,j as f64).map(|v| v*1e-310));
    for (key, start, end, budget, controls) in [
        ("line-diagonal",[0.,0.],[1.,1.],48,&planar),
        ("line-reversed",[1.,1.],[0.,0.],48,&planar),
        ("line-iso-u",[0.,0.25],[1.,0.25],32,&planar),
        ("line-iso-v",[1.,0.75],[1.,0.25],32,&planar),
        ("line-budget-first",[0.,0.],[1.,1.],1,&planar),
        ("line-budget-late",[0.,0.],[1.,1.],47,&planar),
        ("line-coincident",[0.,0.],[0.,0.],48,&planar),
        ("line-domain",[0.,0.],[-1.,1.],48,&planar),
        ("line-infinite",[0.,0.],[f64::INFINITY,1.],48,&planar),
        ("line-negative-weight",[0.,0.],[1.,1.],48,&negative),
        ("line-subnormal-weight",[0.,0.],[1.,1.],48,&tiny),
    ] {
        let mut work = budget;
        let result = extract([1,1], &knots,[2,2], controls, start,end,&mut work,|h| *h);
        data(key,result,Some(work));
    }
}

fn multispan() {
    let knots = [vec![0.,0.,0.,0.375,1.,1.,1.], vec![0.,0.,0.625,1.,1.]];
    let mut controls = grid(4,3,|i,j| {
        let (u,v) = (i as f64, j as f64);
        let w = 1. + u*0.25 + v*0.125;
        [u*w,v*w,(u*u+u*v+v)*w,w]
    });
    for (key,start,end) in [
        ("tensor-asymmetric",[0.125,0.125],[0.875,0.875]),
        ("tensor-reversed",[0.875,0.875],[0.125,0.125]),
        ("tensor-coincident-knots",[0.,0.25],[0.75,1.]),
        ("tensor-iso-on-knot",[0.375,0.125],[0.375,0.875]),
        ("tensor-outside-moving",[0.1,0.59],[0.9,0.95]),
    ] {
        let mut work = 1000;
        let result = extract([2,1],&knots,[4,3],&controls,start,end,&mut work,|h| *h);
        data(key,result,Some(work));
    }
    for point in &mut controls {
        for (d, delta) in [1e7, -2e7, 4e7].into_iter().enumerate() {
            point[d] += point[3] * delta;
        }
    }
    let mut work = 1000;
    let result = extract([2,1],&knots,[4,3],&controls,[0.125,0.125],[0.875,0.875],&mut work,|h| *h);
    data("tensor-translated",result,Some(work));
}

fn breaks() {
    let knots = [vec![0.,0.,0.5,0.5,1.,1.],vec![0.,0.,1.,1.]];
    for (key, xs, start, end) in [
        ("break-joined",[0.,0.5,0.5,1.],[0.125,0.125],[0.875,0.875]),
        ("break-jump",[0.,0.5,0.75,1.],[0.125,0.125],[0.875,0.875]),
        ("break-start-left",[0.,0.5,0.75,1.],[0.5,0.125],[0.,0.875]),
        ("break-iso-right",[0.,0.5,0.75,1.],[0.5,0.125],[0.5,0.875]),
    ] {
        let mut work = 500;
        let controls = grid(4,2,|i,j| plane(xs[i],j as f64));
        let result = extract([1,1],&knots,[4,2],&controls,start,end,&mut work,|h| *h);
        data(key,result,Some(work));
    }
    let knots = [std::iter::repeat_n(0.,10).chain(std::iter::repeat_n(1.,10)).collect(),
        std::iter::repeat_n(0.,9).chain(std::iter::repeat_n(1.,9)).collect()];
    let controls = grid(10,9,|i,j| plane(i as f64,j as f64));
    let mut work = 1000;
    let result = extract([9,8],&knots,[10,9],&controls,[0.,0.],[1.,1.],&mut work,|h| *h);
    data("line-degree-limit",result,Some(work));
}

fn basis_and_row() {
    for (key, knots, t) in [
        ("split-interior",&[0.,0.25,0.5,1.][..],0.4),
        ("split-repeat",&[0.,0.,0.,1.][..],0.),
        ("split-outside",&[0.,0.,1.][..],2.),
    ] {
        emit(key, split_basis(knots,t).map_or_else(|| vec![0.],|(l,r)| vec![1.,l,r]));
    }
    for (key, knots, a, b) in [
        ("basis-nonuniform",&[0.,0.25,0.5,1.][..],0.3,0.4),
        ("basis-quadratic",&[0.,0.,1.,1.][..],0.25,0.75),
        ("basis-disjoint",&[0.,0.,1.,1.][..],1.,2.),
        ("basis-interior-knot",&[0.,0.25,0.5,1.][..],0.3,0.6),
        ("basis-short",&[0.][..],0.,1.),
    ] {
        match basis_bezier(knots,a,b) {
            Ok(values) => emit(key,[1.].into_iter().chain(values)),
            Err(error) => emit(key,[code(error)]),
        }
    }
    let knots = [0.,0.,0.,0.375,1.,1.,1.];
    let controls = [[0.,0.,0.,1.],[1.,-1.,0.,0.5],[2.,0.,-2.,1.5],[3.,1.,1.,1.]];
    for (key,a,b) in [("row-crossing",0.125,0.875),("row-one-span",0.5,0.875),
        ("row-from-knot",0.375,1.),("row-invalid",0.5,1.25)] {
        data(key,restrict_row(2,&knots,&controls,[a,b]),None);
    }
}

fn main() {
    basic();
    multispan();
    breaks();
    basis_and_row();
}
