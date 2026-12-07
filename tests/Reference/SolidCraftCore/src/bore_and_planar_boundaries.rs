// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::{board_drill as drill, bore_copies as bore, footprint, line_split, make_cylinder};
use solidcore_record::{Vec2, brep::{Brep, EdgeUseRef, Loop, Surface}};
use std::f64::consts::FRAC_PI_2;

const O: [f64; 3] = [0., 0., 0.];
const Z: [f64; 3] = [0., 0., 1.];

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn yes(key: &str, value: bool) {
    emit(key, [if value { 1. } else { 0. }]);
}

fn bore_at(x: f64, radius: f64, span: Option<[f64; 2]>) -> bore::Bore {
    bore::Bore { origin: [x, 0., 0.], axis: Z, radius, ends: span.map(|ends| ends.map(|z| [x, 0., z])) }
}

fn extent(key: &str, record: &Brep, faces: &[usize], origin: [f64; 3], axis: [f64; 3]) {
    match bore::extent(record, faces, origin, axis) {
        Some(x) => emit(key, [1., x.span[0], x.span[1], x.reach]),
        None => emit(key, [0.]),
    }
}

fn boundary(key: &str, record: &Brep, face: usize, group: &[usize]) {
    match bore::face_loops(record, face, group) {
        Some(rows) => emit(key, [1.].into_iter().chain(rows.into_iter().flatten().map(|i| i as f64))),
        None => emit(key, [0.]),
    }
}

fn bores() {
    let through = bore_at(0.,3.,None);
    let top = bore_at(0.,3.,Some([3.,8.]));
    for (key, a, b) in [
        ("rel-same", through, bore_at(0.,3.,None)),
        ("rel-shares", through, bore_at(5.,3.,None)),
        ("rel-touch", through, bore_at(6.,3.,None)),
        ("rel-touch-slack", through, bore_at(6.0000001,3.,None)),
        ("rel-apart", through, bore_at(6.00002,3.,None)),
        ("rel-blind-apart", top, bore_at(3.,3.,Some([-8.,-3.]))),
        ("rel-blind-shares", top, bore_at(3.,3.,Some([5.,10.]))),
        ("rel-blind-same", top, bore_at(0.,3.,Some([10.,5.]))),
        ("rel-blind-touch", top, bore_at(0.,3.,Some([-5.,3.]))),
        ("rel-blind-short", top, bore_at(0.,3.,Some([-5.,3.000001]))),
        ("rel-mixed-same-axis", top, through),
        ("rel-mixed-side", top, bore_at(4.,3.,None)),
        ("rel-near-coaxial", through, bore_at(0.000399,3.,None)),
        ("rel-past-coaxial", through, bore_at(0.000401,3.,None)),
        ("rel-slanted", through, bore::Bore { axis: [0.6,0.,-0.8], ..bore_at(1.,3.,None) }),
        ("rel-opposed", top, bore::Bore { axis: [0.,0.,-1.], ..bore_at(0.,3.,Some([7.,4.])) }),
    ] {
        let kind = match bore::relate(&a,&b) { bore::Relation::Apart => 0., bore::Relation::Same => 1., bore::Relation::RunTogether => 2. };
        emit(key,[kind]);
    }
    let turn = |angle: f64| { let (sin,cos) = angle.to_radians().sin_cos(); [sin,0.,cos] };
    for (key, first, second) in [
        ("sense-same",Z,[0.,0.,3.]), ("sense-opposed",[0.,0.,2.],[0.,0.,-1.]),
        ("sense-skew",Z,[0.,1.,0.]), ("sense-zero",O,Z), ("sense-tiny",[0.,0.,1e-13],Z),
        ("sense-within",Z,turn(0.02559)), ("sense-beyond",Z,turn(0.02561)),
        ("sense-anti-within",Z,turn(179.97441)), ("sense-anti-beyond",Z,turn(179.97439)),
    ] {
        emit(key,[bore::along(first,second).unwrap_or(0.)]);
    }
    emit("axis-levels", [
        bore::level([1.,0.,0.],[0.,0.,2.],[4.,4.,9.]),
        bore::level([1.,0.,0.],[0.,0.,-2.],[4.,4.,9.]),
        bore::across([1.,0.,0.],[0.,0.,2.],[4.,4.,9.]),
        bore::across([1.,0.,0.],O,[4.,4.,9.]),
    ]);
}

fn face_cases() {
    let (body, _) = make_cylinder(O, 3., 10.).unwrap().to_record().unwrap();
    let wall = body.faces.iter().position(|face| matches!(face.surface, Surface::Cylinder { .. } | Surface::Cone { .. })).unwrap();
    let caps = (0..body.faces.len()).filter(|i| *i != wall).collect::<Vec<_>>();
    extent("extent-wall", &body, &[wall], [1.,0.,1.], Z);
    extent("extent-all-reversed", &body, &[wall, caps[0], caps[1]], [0.,0.,1.], [0.,0.,-1.]);
    extent("extent-none", &body, &[], O, Z);
    extent("extent-missing", &body, &[wall, usize::MAX], O, Z);
    boundary("loops-wall", &body, wall, &[]);
    boundary("loops-wall-group", &body, wall, &caps[..1]);
    boundary("loops-wall-all", &body, wall, &caps);
    boundary("loops-cap", &body, caps[0], &[wall]);
    boundary("loops-missing", &body, usize::MAX, &[]);

    let mut point = body.clone();
    point.faces[wall].loops = vec![Loop::Vertex { vertex: 0 }];
    extent("extent-point", &point, &[wall], O, Z);
    boundary("loops-point", &point, wall, &[]);

    let mut bad = body.clone();
    let Loop::Edges { edges } = &mut bad.faces[wall].loops[0] else { unreachable!() };
    let edge = edges[0].edge;
    edges[0].edge = u32::MAX;
    boundary("loops-invalid-edge", &bad, wall, &[]);
    extent("extent-invalid-edge", &bad, &[wall], O, Z);
    edges_restored(&mut bad, wall, edge);
    bad.edges[edge as usize].vertices[0] = u32::MAX;
    extent("extent-invalid-vertex", &bad, &[wall], O, Z);

    let mut split = body;
    split.faces.resize(4, split.faces[wall].clone());
    split.edges.resize(8, split.edges[0].clone());
    let Loop::Edges { edges } = &split.faces[wall].loops[0] else { unreachable!() };
    let example = edges[0].clone();
    let edge_loop = |numbers: &[u32]| Loop::Edges { edges: numbers.iter().map(|&e| {
        let mut row = example.clone(); row.edge = e; row
    }).collect() };
    split.faces[0].loops = vec![edge_loop(&[0,1,2,3,4,5]), edge_loop(&[6,4,6,7,0])];
    for (index, neighbors) in [&[1][..], &[1], &[2], &[2], &[3], &[1], &[0], &[2,3,1]].into_iter().enumerate() {
        split.edges[index].uses = [0_u32].into_iter().chain(neighbors.iter().copied()).map(|face|
            EdgeUseRef { face, r#loop:0, position:0, upper:false }).collect();
    }
    boundary("loops-split-neighbors", &split, 0, &[1]);
    boundary("loops-split-multi", &split, 0, &[1,3]);
}

fn edges_restored(record: &mut Brep, face: usize, edge: u32) {
    let Loop::Edges { edges } = &mut record.faces[face].loops[0] else { unreachable!() };
    edges[0].edge = edge;
}

fn planar() {
    let split = |key, a, b, points: &[[f64; 2]], tol| {
        let v = |[x,y]: [f64; 2]| Vec2 { x, y };
        let found = line_split::points_along_segment(v(a),v(b),&points.iter().copied().map(v).collect::<Vec<_>>(),tol);
        emit(key, [found.len() as f64].into_iter().chain(found));
    };
    let points = [[0.,0.],[10.,0.],[4.,0.],[4.,0.],[7.,0.5],[12.,0.]];
    split("split-line",[0.,0.],[10.,0.],&points,1e-6);
    split("split-zero",[0.,0.],[0.,0.],&points,1e-6);
    split("split-invalid",[0.,0.],[f64::INFINITY,0.],&points,1e-6);
    split("split-tolerance",[0.,0.],[10.,0.],&points,f64::NAN);
    let stations = [[1.,0.],[9.,0.],[8.,0.],[4.,1.],[4.5,0.],[5.2,0.],[2.,1.1],
        [f64::NAN,0.],[4.,0.5]];
    split("split-stations",[0.,0.],[10.,0.],&stations,1.);
    split("split-reversed",[10.,0.],[0.,0.],&stations,1.);

    let square = vec![vec![[0.,0.],[10.,0.],[10.,10.],[0.,10.]]];
    let mut frame = square.clone();
    frame.push(vec![[2.,2.],[8.,2.],[8.,8.],[2.,8.]]);
    let w = 1. / 256.;
    let thin = vec![vec![[-w,-1.],[w,-1.],[w,1.],[-w,1.]]];
    for (key, path, region) in [
        ("path-enter", &[[-5.,5.],[15.,5.]][..], &square),
        ("path-single", &[[5.,5.]], &square),
        ("path-boundary", &[[0.,-5.],[0.,15.]], &square),
        ("path-single-boundary", &[[0.,5.]], &square),
        ("path-corner", &[[-1.,1.],[1.,-1.]], &square),
        ("path-sliver", &[[1e-6,1e-6],[10.-1e-6,1e-6],[10.-1e-6,10.-1e-6],[1e-6,10.-1e-6],[1e-6,1e-6]], &square),
        ("path-hole", &[[5.,5.]], &frame),
        ("path-frame", &[[1.,5.]], &frame),
        ("path-thin", &[[-1.,0.],[1.,0.]], &thin),
        ("path-thin-split", &[[-1.,0.],[0.,0.],[1.,0.]], &thin),
        ("path-thin-seam", &[[0.,0.],[1.,0.],[1.,5.],[-1.,5.],[-1.,0.],[0.,0.]], &thin),
        ("path-thin-start", &[[0.,0.],[1.,0.]], &thin),
        ("path-thin-end", &[[-1.,0.],[0.,0.]], &thin),
        ("path-empty", &[], &frame),
    ] {
        yes(key,footprint::path_runs_inside(path,std::slice::from_ref(region),1./64.));
    }
    yes("path-across-two",footprint::path_runs_inside(&[[-1.,0.],[1.,0.]], &[square,thin], 1./64.));

    let outline = vec![vec![[-20.,0.],[20.,0.],[20.,40.],[-20.,40.]]];
    for (key, c, size, angle) in [
        ("drill-along",[0.,1.],[4.,0.5],0.), ("drill-across",[0.,1.],[4.,0.5],FRAC_PI_2),
        ("drill-short-width",[0.,1.],[0.5,4.],0.), ("drill-round-touch",[0.,0.5],[1.,1.],0.),
        ("drill-round-clear",[0.,0.51],[1.,1.],0.), ("drill-corner-touch",[20.3,-0.3],[1.,1.],0.),
        ("drill-corner-clear",[20.4,-0.4],[1.,1.],0.), ("drill-middle-crosses",[0.,0.],[4.,0.1],FRAC_PI_2),
        ("drill-center-clear",[0.,20.],[3.2,3.2],0.), ("drill-position-invalid",[f64::NAN,1.],[1.,1.],0.),
        ("drill-size-negative",[0.,0.5],[-1.,1.],0.), ("drill-angle-invalid",[0.,0.5],[1.,1.],f64::NAN),
        ("drill-zero",[0.,0.],[0.,0.],0.), ("drill-zero-width",[0.,0.5],[0.,1.],0.),
    ] {
        yes(key,drill::hole_reaches_loops(c,size,angle,&outline));
    }
    for (key, p) in [
        ("wall-straight",[0.5,1.]), ("wall-end",[0.,-2.]), ("wall-chord",[0.,1.998]),
        ("wall-outside",[2.,0.]), ("wall-invalid",[0.5,f64::INFINITY]),
    ] {
        yes(key,solidcore::geom::board_drill::on_hole_wall([0.,0.],[4.,1.],FRAC_PI_2,p));
    }
    let at = |angle: f64| { let (s,c) = angle.to_radians().sin_cos(); [c/2.,s/2.] };
    let (p,q) = (at(15.),at(45.));
    let chord = [p,[(p[0]+q[0])/2.,(p[1]+q[1])/2.],q];
    for (key, points, sag) in [
        ("wall-side-sag",&chord[..],0.02), ("wall-side-no-sag",&chord,0.),
        ("wall-side-no-points",&[],0.02), ("wall-side-invalid",&chord,f64::NAN),
    ] {
        yes(key,drill::side_on_hole_wall([0.,0.],[1.,1.],0.,points,sag));
    }
    emit("drill-directions", [[2.,1.],[1.,4.],[0.,1.],[1.,1.],[f64::NAN,1.]]
        .map(|p| drill::direction_angle([1.,1.],p)));
}

fn main() {
    bores();
    face_cases();
    planar();
}
