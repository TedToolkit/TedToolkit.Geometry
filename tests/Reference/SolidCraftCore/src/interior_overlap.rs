// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the contact and planar disjointness regressions from query/planar_disjoint.rs.

use solidcore::geom::certified::Verdict;
use solidcore::kernel::UpstreamFixes;
use solidcore::primitive::api_primitives::{create_box, create_cylinder};
use solidcore::query::contact::interiors_disjoint;
use solidcore::topology::brep::p5::transform;
use solidcore::{Brep, Kernel, Point3, Vec3};
use solidcore::boolean::api_brep::boolean_difference;
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore_ops::body::make_box;

fn p([x, y, z]: [f64; 3]) -> Point3 { Point3::new(x, y, z) }
fn cube(k: &mut Kernel, o: [f64; 3], [x, y, z]: [f64; 3]) -> Brep { create_box(k, p(o), x, y, z).unwrap() }
fn bore(k: &mut Kernel, x: f64, y: f64, z: f64, r: f64, h: f64) -> Brep { create_cylinder(k, p([x,y,z]), r, h).unwrap() }
fn slot(k: &mut Kernel, large: bool) -> Brep {
    let (o, s, h, w) = if large { ([-40., -40., 0.], [100., 100., 12.], 16., 18.) }
        else { ([-20., -20., 0.], [50., 50., 10.], 14., 10.) };
    let plate = cube(k, o, s);
    let opening = cube(k, [0., 0., -2.], [w, w, h]);
    let mut plate = boolean_difference(k, plate, opening).unwrap();
    if large {
        for x in [-20., 38.] {
            let hole = bore(k, x, 9., -2., 3., 16.);
            plate = boolean_difference(k, plate, hole).unwrap();
        }
    }
    plate
}
fn hollow(k: &mut Kernel, outer: f64, inner: f64) -> Brep {
    let a = cube(k, [-outer; 3], [2. * outer; 3]);
    let b = cube(k, [-inner; 3], [2. * inner; 3]);
    boolean_difference(k, a, b).unwrap()
}
fn drilled(k: &mut Kernel, z: f64, height: f64, extra: bool) -> Brep {
    let outer = cube(k, [-20., -20., z], [40., 40., height]);
    let hole = bore(k, 0., 0., z - 2., 3., height + 4.);
    let body = boolean_difference(k, outer, hole).unwrap();
    if extra {
        let eye = bore(k, 12., 0., z - 2., 2., height + 4.);
        boolean_difference(k, body, eye).unwrap()
    } else { body }
}
fn code(v: Verdict) -> i32 { match v { Verdict::Yes => 1, Verdict::No => 0, Verdict::Undecided => -1 } }
fn emit(k: &Kernel, key: &str, mut a: Brep, mut b: Brep) {
    let forward = code(interiors_disjoint(k, &mut a, &mut b).unwrap());
    let reverse = code(interiors_disjoint(k, &mut b, &mut a).unwrap());
    println!("{key}\t{forward}\t{reverse}");
}

fn main() {
    solidcore_ops::session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied()).unwrap();
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (key, origin, size) in [
        ("far", [20., 0., 0.], [10.; 3]), ("gap", [10.00003, 0., 0.00003], [10.; 3]),
        ("flush", [10., 0., 0.00003], [10.; 3]), ("overlap", [9.9, 0., 0.], [10.; 3]),
        ("slab", [10. - 5e-7, 0., 0.], [10.; 3]), ("same", [0.; 3], [10.; 3]),
        ("nested", [2., 2., 2.], [2.; 3]), ("corner", [10.; 3], [10.; 3]),
    ] {
        let a = cube(&mut k, [0.; 3], [10.; 3]);
        let b = cube(&mut k, origin, size);
        emit(&k, key, a, b);
    }
    let a = cube(&mut k, [-10., -2., 0.], [20., 4., 5.]);
    let b = cube(&mut k, [-2., -10., -1.], [4., 20., 7.]);
    emit(&k, "crossing-bars", a, b);
    let a = hollow(&mut k, 4., 2.);
    let b = hollow(&mut k, 3., 1.);
    emit(&k, "hollow-overlap", a, b);
    let a = hollow(&mut k, 4., 2.);
    let b = cube(&mut k, [-0.5; 3], [1.; 3]);
    emit(&k, "hollow-free", a, b);

    for (key, depth) in [("slot-flush", 0.), ("slot-overlap", 0.5), ("slot-fine", 3e-5), ("slot-subzone", 5e-6)] {
        let plate = slot(&mut k, false);
        let z = if depth == 0. { 3e-5 } else { 0. };
        let tenon = cube(&mut k, [-depth, 0., z], [10.; 3]);
        emit(&k, key, plate, tenon);
    }
    for (key, depth) in [("window-flush", 0.), ("window-overlap", 0.05)] {
        let plate = slot(&mut k, true);
        let z = if depth == 0. { 3e-5 } else { 0. };
        let tenon = cube(&mut k, [-depth, 0., z], [18., 18., 12.]);
        emit(&k, key, plate, tenon);
    }
    let plate = drilled(&mut k, 0., 10., false);
    let mut block = drilled(&mut k, 10., 5., false);
    let (s,c) = std::f64::consts::PI.sin_cos();
    let pose = Axis2Placement::new(Point3::ZERO, Vec3::new(c,s,0.), Vec3::new(-s,c,0.));
    transform(&mut k, &mut block, &pose, None, false).unwrap();
    emit(&k, "drilled-flush", plate, block);
    let plate = drilled(&mut k, 0., 10., false);
    let block = drilled(&mut k, 10. - 5e-7, 5., false);
    emit(&k, "drilled-slab", plate, block);

    for (key, x, r) in [("matching-pin", 0., 3.), ("oversized-pin", 0., 3.01), ("eccentric-pin", 5e-4, 3.)] {
        let plate = drilled(&mut k, 0., 10., true);
        let pin = bore(&mut k, x, 0., -5., r, 20.);
        emit(&k, key, plate, pin);
    }
    for (key, x) in [("tangent-pin", 13.), ("biting-pin", 13. - 1e-4)] {
        let plate = cube(&mut k, [0., -20., 0.], [10., 40., 10.]);
        let pin = bore(&mut k, x, 0., -2., 3., 14.);
        emit(&k, key, plate, pin);
    }
    let a = cube(&mut k, [0.; 3], [10.; 3]);
    let b = bore(&mut k, 0., 5., 0., 2., 10.);
    emit(&k, "curved-undetermined", a, b);

    let a = make_box([0.; 3], [10.; 3]).unwrap();
    let b = make_box([10., 0., 3e-5], [10.; 3]).unwrap();
    println!("ops-flush\t{}", i32::from(a.interiors_disjoint(&b).unwrap().unwrap()));
}
