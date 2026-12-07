// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the section-corner and tube-cope kernel and Ops regressions.

use solidcore::prism::profile::{Loop2, Seg2};
use solidcore::query::section_corners as sc;
use solidcore::math::Point2;
use solidcore::{Point3, Vec3};
use solidcore_ops::section_corners::reach_past;
use solidcore_ops::tube_cope as tc;
use solidcore_record::{Plane, Vec3 as R};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn scalar(key: &str, value: solidcore::Result<Option<f64>>) {
    match value {
        Ok(Some(v)) => emit(key, [1., v]),
        Ok(None) => emit(key, [0.]),
        Err(_) => emit(key, [-1.]),
    }
}

fn xyz(v: Vec3) -> [f64; 3] { [v.x, v.y, v.z] }
fn record(v: Vec3) -> R { R::new(v.x, v.y, v.z) }
fn rv(v: R) -> [f64; 3] { [v.x, v.y, v.z] }
fn p(x: f64, y: f64, z: f64) -> Point3 { Point3::new(x, y, z) }
fn rr(x: f64, y: f64, z: f64) -> R { R::new(x, y, z) }

fn corners(key: &str, segs: Vec<Seg2>) {
    let result = sc::measure_corner_turns(&Loop2 { segs });
    let finite = result.sharpest_turn.is_finite();
    emit(key, [result.winding, if finite { result.sharpest_turn } else { 0. }, f64::from(u8::from(finite)),
        f64::from(u8::from(result.inward_arcs.iter().any(|&x| x) || result.sharpest_turn < -1e-9))]
        .into_iter().chain(result.inward_arcs.into_iter().map(|x| f64::from(u8::from(x)))));
}

fn lines(pts: &[[f64; 2]]) -> Vec<Seg2> {
    pts.iter().zip(pts.iter().cycle().skip(1)).map(|(&[x,y], &[a,b])|
        Seg2::Line { a: Point2::new(x,y), b: Point2::new(a,b) }).collect()
}

fn section_cases() {
    let angle = [[0.,0.], [4.,0.], [4.,1.], [1.,1.], [1.,4.], [0.,4.]];
    corners("turn-sharp", lines(&angle));
    let mut reversed = angle;
    reversed.reverse();
    corners("turn-reversed", lines(&reversed));
    corners("turn-box", lines(&[[0.,0.], [4.,0.], [4.,1.], [0.,1.]]));
    let mut filleted = lines(&[[0.,0.], [4.,0.], [4.,1.], [2.,1.], [1.,2.], [1.,4.], [0.,4.]]);
    filleted[3] = Seg2::Arc { center: Point2::new(2.,2.), radius: 1., start: -FRAC_PI_2, sweep: -FRAC_PI_2 };
    corners("turn-filleted", filleted);
    corners("turn-circle", (0..4).map(|i| Seg2::Arc { center: Point2::new(0.,0.), radius: 4.,
        start: f64::from(i) * FRAC_PI_2, sweep: FRAC_PI_2 }).collect());
    corners("turn-empty", vec![]);

    let rect = [p(-100.,-100.,0.),p(10.,-100.,0.),p(10.,16.,0.),p(-100.,16.,0.)];
    let section = [p(-8.,8.,-1.),p(8.,-8.,-1.),p(8.,-8.,1.),p(-8.,8.,1.)];
    let toward = p(1.,1.,0.);
    scalar("box-vertex", sc::exit_through_box(section[0], toward, &rect));
    scalar("box-away", sc::exit_through_box(p(20.,0.,0.), Vec3::X, &rect));
    scalar("box-edge", sc::reach_through_box(Point3::ZERO, toward, &[section], &rect));
    scalar("box-alone", sc::reach_through_box(Point3::ZERO, toward, &[], &rect));
    scalar("box-axial", sc::reach_through_box(Point3::ZERO, Vec3::Z, &[section], &rect));
    scalar("box-collapsed", sc::reach_through_box(Point3::ZERO, toward, &[], &[Point3::ZERO;4]));
    scalar("box-invalid", sc::reach_through_box(Point3::ZERO, Vec3::ZERO, &[section], &rect));
    scalar("box-bad-corner", sc::reach_through_box(Point3::ZERO, toward,
        &[[section[0], section[1], section[2], p(f64::NAN,0.,0.)]], &rect));

    let near = (Point3::ZERO, p(100.,0.,0.), 10.);
    let far = (p(0.,100.,0.), p(100.,100.,0.), 10.);
    let z = Vec3::Z;
    let axis = (near.0, near.1);
    scalar("round-rise", sc::exit_through_round(p(5.,0.,0.), 2. * z, axis, near.2));
    scalar("round-diagonal", sc::exit_through_round(p(0.,0.,-30.),p(1.,0.,1.), axis, near.2));
    scalar("round-axial", sc::exit_through_round(Point3::ZERO, Vec3::X, axis, near.2));
    scalar("round-miss", sc::exit_through_round(p(0.,0.,20.), Vec3::Y, axis, near.2));
    scalar("round-bad-radius", sc::exit_through_round(Point3::ZERO, z, axis, f64::NAN));
    scalar("round-bad-axis", sc::exit_through_round(Point3::ZERO, z, (Point3::ZERO,p(f64::INFINITY,0.,0.)), near.2));
    let slant = [p(45.,-5.,-3.),p(55.,-5.,-3.),p(55.,5.,2.),p(45.,5.,2.)];
    let end = p(50.,0.,0.);
    scalar("round-edge", sc::reach_through_rounds(end,z,&[slant],&[near,far],1000.).map(Some));
    scalar("round-limit", sc::reach_through_rounds(end,z,&[slant],&[near],4.).map(Some));
    scalar("round-unengaged", sc::reach_through_rounds(end,z,&[slant],&[far],1000.).map(Some));
    scalar("round-past-axis", sc::reach_through_rounds(p(120.,0.,0.),z,&[],&[near],1000.).map(Some));
    scalar("round-bad-limit", sc::reach_through_rounds(end,z,&[],&[near],f64::NAN).map(Some));
    scalar("round-degenerate", sc::reach_through_rounds(Point3::ZERO,z,&[],&[(Point3::ZERO,Point3::ZERO,2.)],5.).map(Some));
    let double_root = [p(-1.,-9.4,0.), p(1.,-9.4,0.), p(1.,2.1,0.), p(-1.,2.1,0.)];
    let shifted = (p(-100.,0.5,0.),p(100.,0.5,0.),10.);
    scalar("round-double-root", sc::reach_through_rounds(Point3::ZERO,z,&[double_root],&[shifted],1000.).map(Some));
    let h = FRAC_1_SQRT_2;
    let corner = |a: f64, b: f64| p(a*h,b,-a*h);
    let tilted = [corner(-5.,-2.),corner(5.,-2.),corner(5.,2.),corner(-5.,2.)];
    scalar("round-tilted", sc::reach_through_rounds(Point3::ZERO,p(h,0.,h),&[tilted],&[(p(-100.,0.,0.),p(100.,0.,0.),10.)],1000.).map(Some));
    let (x, y) = sc::square_axes(p(1.,2.,-2.)).unwrap();
    emit("square-axes", xyz(x).into_iter().chain(xyz(y)));
    let body = solidcore_ops::make_box([0.;3], [2.,3.,4.]).unwrap();
    emit("body-reach-diagonal", [reach_past(&body, record(p(1.,1.,1.)),record(p(1.,2.,3.))).unwrap()]);
    emit("body-reach-behind", [reach_past(&body, record(p(0.,0.,10.)),record(z)).unwrap()]);
    emit("body-levels", body.levels_along([1.,1.,1.], [0.,2.,0.], [0.,1.,-3.]).unwrap());
}

fn fitted(key: &str, end: &tc::Terminal, radius: f64, mate: tc::Mate, boxes: &[tc::Box3]) {
    let values = match tc::fit(end,radius,&mate,boxes) {
        Ok(Ok(f)) => vec![0., f.origin.x, f.origin.y, f.origin.z, f.depth],
        Ok(Err(tc::Refusal::OffAxis { distance })) => vec![1.,distance],
        Ok(Err(tc::Refusal::Smaller { mate_diameter, tube_diameter })) => vec![2.,mate_diameter,tube_diameter],
        Ok(Err(tc::Refusal::Parallel { sine })) => vec![3.,sine],
        Ok(Err(tc::Refusal::PastTerminal)) => vec![4.],
        Ok(Err(tc::Refusal::MateEnd)) => vec![5.],
        Ok(Err(tc::Refusal::MateCope)) => vec![6.],
        Ok(Err(tc::Refusal::MeetsOther)) => vec![7.],
        Err(_) => vec![-1.],
    };
    emit(key, values);
}

fn develop(key: &str, end: &tc::Terminal, radius: f64, depth: f64, mates: &[(R,f64)], seam: f64, tol: f64, max: usize, cancel: bool) {
    let shape = tc::Cope { end, radius, mates, depth };
    let result = match tc::template(&shape,seam,tol,max,&||cancel) {
        Ok(Ok(t)) => {
            let n = t.points.len()-1;
            let mut v = vec![0.,n as f64,t.circumference,t.outer_diameter];
            v.extend(rv(t.seam_direction));
            for i in 0..=8 { v.extend(t.points[i*n/8]); }
            v
        }
        Ok(Err(tc::TemplateRefusal::TooManySegments)) => vec![1.],
        Ok(Err(tc::TemplateRefusal::OutsideDepth)) => vec![2.],
        Ok(Err(tc::TemplateRefusal::Cancelled)) => vec![3.],
        Err(_) => vec![-1.],
    };
    emit(key,result);
}

fn cope_cases() {
    let plane = Plane { origin: R::ZERO, x: R::Y, y:R::Z };
    let end = tc::terminal_at(&plane,200.,false).unwrap();
    let last = tc::terminal_at(&Plane { origin: rr(5.,0.,0.), ..plane },10.,true).unwrap();
    emit("terminal-end", rv(last.origin).into_iter().chain(rv(last.axis)).chain(rv(last.x)).chain(rv(last.y)).chain([last.length]));
    emit("terminal-invalid", [f64::from(u8::from(tc::terminal_at(&Plane { y:R::Y, ..plane },10.,false).is_err()))]);
    let base = tc::Mate { origin: rr(0.,-150.,0.), axis:R::Y, radius:30., length:300., coped_start:0., coped_end:0. };
    let near = tc::Mate { origin:rr(-0.99999901,-0.0014,0.), axis:rr(0.99999901,0.0014,0.), radius:0.005,
        length:20., ..base };
    let long = tc::terminal_at(&plane,7.2,false).unwrap();
    let short = tc::terminal_at(&plane,7.12,false).unwrap();
    fitted("fit-square",&end,20.,base,&[]);
    fitted("fit-snap",&end,20.,tc::Mate { origin:rr(6e-8,-150.,0.), ..base },&[]);
    fitted("fit-off-axis",&end,20.,tc::Mate { origin:rr(20.,-150.,0.), ..base },&[]);
    fitted("fit-smaller",&end,20.,tc::Mate { radius:15., ..base },&[]);
    fitted("fit-parallel",&end,20.,tc::Mate { origin:rr(-150.,0.,0.), axis:R::X, ..base },&[]);
    fitted("fit-mate-start",&end,20.,tc::Mate { origin:rr(0.,-10.,0.), ..base },&[]);
    fitted("fit-mate-cope",&end,20.,tc::Mate { coped_start:130., ..base },&[]);
    fitted("fit-mate-open",&end,20.,tc::Mate { coped_start:129., ..base },&[]);
    let box3 = tc::line_box(rr(0.,100.,0.),rr(10.,100.,0.),20.);
    fitted("fit-other-piece",&end,20.,base,&[box3]);
    fitted("fit-short",&short,0.005,near,&[]);
    fitted("fit-near-unit",&long,0.005,near,&[]);
    fitted("fit-invalid",&end,20.,tc::Mate { axis:rr(0.,2.,0.), ..base },&[]);
    emit("cope-line-box",rv(box3.min).into_iter().chain(rv(box3.max)));
    let arc = tc::arc_box(rr(3.,4.,0.),R::ZERO,2.);
    emit("cope-arc-box",rv(arc.min).into_iter().chain(rv(arc.max)));
    for (key, a,b,l) in [("ends-clear",30.,40.,100.),("ends-touch",50.,50.,100.),
        ("ends-margin",50.,49.999995,100.),("ends-nan",f64::NAN,0.,100.)] {
        emit(key,[f64::from(u8::from(tc::ends_cross(a,b,l)))]);
    }
    let equal = [(R::Y,20.)];
    develop("template-square",&end,20.,20.,&equal,0.,0.05,65536,false);
    develop("template-multi",&end,20.,40.,&[(R::Y,25.),(R::Z,30.)],0.7,0.2,65536,false);
    develop("template-budget",&end,20.,20.,&equal,0.,1e-6,65536,false);
    develop("template-depth",&end,20.,10.,&equal,0.,0.05,65536,false);
    develop("template-cancel",&end,20.,20.,&equal,0.,0.05,65536,true);
    develop("template-near-unit",&long,0.005,7.142854,&[(near.axis,0.005)],0.,0.01,65536,false);
    develop("template-invalid",&end,20.,20.,&[(R::X,20.)],0.,0.05,65536,false);
}

fn main() { section_cases(); cope_cases(); }
