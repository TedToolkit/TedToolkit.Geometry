// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Kernel, Result, Vec3};
use solidcore::geom::datum::*;
use std::f64::consts::PI;

const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;

fn v(x:f64,y:f64,z:f64) -> Vec3 { Vec3::new(x,y,z) }

fn emit(key: &str, data: impl IntoIterator<Item=f64>) {
    print!("{key}");
    for value in data {
        print!("\t{value:.17e}");
    }
    println!();
}

fn report<T>(key: &str, result: Result<T>, read: impl FnOnce(T) -> Vec<f64>) {
    match result {
        Ok(value) => emit(key, [1.].into_iter().chain(read(value))),
        Err(error) => {
            let code = match error.datum_failure() {
                Some(DatumFailure::ParallelPlanes) => 0.,
                Some(DatumFailure::ParallelLines) => -1.,
                Some(DatumFailure::LineParallelToPlane) => -2.,
                Some(DatumFailure::LineSquareToPlane) => -3.,
                Some(DatumFailure::CoincidentPoints) => -4.,
                Some(DatumFailure::CollinearPoints) => -5.,
                Some(DatumFailure::PointOnAxis) => -6.,
                Some(DatumFailure::NotCoplanar) => -7.,
                Some(DatumFailure::NoDirection) => -8.,
                Some(DatumFailure::NoPoints) => -9.,
                None => if matches!(error, solidcore::SolidError::InvalidInput { .. }) { -10. } else { -11. },
                _ => panic!("unexpected datum refusal: {error}"),
            };
            emit(key,[code]);
        }
    }
}

fn point(p: Vec3) -> Vec<f64> { p.to_array().to_vec() }
fn line(x:Line) -> Vec<f64> { x.origin.to_array().into_iter().chain(x.direction.to_array()).collect() }
fn plane(x:Plane) -> Vec<f64> { x.origin.to_array().into_iter().chain(x.x.to_array()).chain(x.y().to_array()).chain(x.normal.to_array()).collect() }
fn plane_at(o:Vec3,n:Vec3) -> Plane { Plane::from_normal(o,n).unwrap() }
fn line_at(o:Vec3,d:Vec3) -> Line { Line::new(o,d).unwrap() }

fn plane_intersections(tol: Tolerances) {
    let xy = Plane::from_axes(O,X,Y).unwrap();
    let slant_a = plane_at(v(10.,0.,0.),v(1.,1.,0.));
    let slant_b = plane_at(v(0.,0.,6.),v(0.,1.,1.));
    let slant_c = plane_at(v(8.,0.,0.),v(1.,0.,1.));
    let z20 = plane_at(v(0.,0.,20.),Z);
    let angle = 0.4_f64.to_radians();
    let tilted = plane_at(O,v(0.,-angle.sin(),angle.cos()));
    let sliver = plane_at(O,v(0.,-1e-8,1.));
    let reach = Tolerances { reach:2000., ..tol };
    for (key,a,b,tolerances) in [
        ("planes-slanted",slant_a,slant_b,tol), ("planes-reversed",slant_b,slant_a,tol),
        ("planes-parallel",xy,z20,tol), ("planes-small-tilt",xy,tilted,tol),
        ("planes-shallow-default",xy,sliver,tol), ("planes-shallow-long-reach",xy,sliver,reach),
    ] {
        report(key,planes_meet(&a,&b,&tolerances),line);
    }
    report("three-slanted",three_planes(&slant_a,&slant_b,&slant_c,&tol),point);
    report("three-one-line",three_planes(&plane_at(O,Y),&plane_at(O,X),&plane_at(O,v(1.,-1.,0.)),&tol),point);
    report("three-parallel-pair",three_planes(&xy,&slant_a,&z20,&tol),point);
    let z = line_at(O,Z);
    report("line-crosses",line_meets_plane(&z,&z20,&tol),point);
    report("line-lies-in-plane",line_meets_plane(&line_at(O,X),&xy,&tol),point);
    report("line-misses-plane",line_meets_plane(&line_at(O,X),&z20,&tol),point);
}

fn lines_and_frames(tol: Tolerances) {
    let x = line_at(O,X);
    let y = line_at(O,Y);
    let z = line_at(O,Z);
    let parallel = line_at(v(0.,2.,0.),-X);
    let skew = line_at(v(1.,1.,3.),Y);
    let nearby = line_at(v(1.,1.,tol.linear),Y);
    let xy = Plane::from_axes(O,X,Y).unwrap();
    for (key, a,b) in [
        ("closest-skew",x,skew),("closest-swapped",skew,x),
        ("closest-meet",x,y),("closest-parallel",x,parallel),
    ] {
        report(key,lines_closest(&a,&b,&tol),|(p,g)| p.to_array().into_iter().chain([g]).collect());
    }
    for (key, a,b) in [
        ("frame-crossed-lines",x,y),("frame-parallel-lines",x,parallel),
        ("frame-skew-lines",x,skew),("frame-gap-at-zone",x,nearby),
        ("frame-same-line",x,line_at(v(4.,0.,0.),-X)),
    ] {
        report(key,plane_through_lines(&a,&b,&tol),plane);
    }
    report("frame-three-points",plane_through_points(v(2.,3.,1.),v(6.,3.,1.),v(2.,7.,2.),&tol),plane);
    report("frame-coincident",plane_through_points(O,O,Y,&tol),plane);
    report("frame-collinear",plane_through_points(O,X,v(2.,0.,0.),&tol),plane);
    report("frame-line-point",plane_through_line_and_point(&x,v(2.,2.,3.),&tol),plane);
    report("frame-on-axis",plane_through_line_and_point(&x,X,&tol),plane);
    report("frame-perpendicular",plane_perpendicular_through_line(&xy,&line_at(v(1.,2.,3.),v(1.,1.,0.)),&tol),plane);
    report("frame-already-square",plane_perpendicular_through_line(&xy,&z,&tol),plane);
    report("frame-square",plane_square_to_line(&z,v(1.,2.,3.)),plane);
    report("frame-relocate",plane_through_point(&xy,v(1.,2.,3.)),plane);
    report("frame-rotate",plane_at_angle(&xy,&line_at(v(0.,2.,0.),X),PI/6.),plane);
    report("frame-bad-angle",plane_at_angle(&xy,&x,f64::NAN),plane);
    report("mid-parallel",midplane(&xy,&plane_at(v(5.,1.,20.),-Z),&tol),plane);
    report("mid-coincident",midplane(&xy,&xy,&tol),plane);
    report("mid-intersect",midplane(&xy,&plane_at(v(0.,2.,0.),-Y),&tol),plane);
}

fn direct(tol: Tolerances) {
    emit("model-default", [tol.linear,tol.reach]);
    emit("extent-box",[extent(&[O,v(3.,4.,0.)],&tol)]);
    emit("extent-empty",[extent(&[],&tol)]);
    let custom=Tolerances {linear:0.1,reach:3.};
    emit("extent-scale",[extent(&[X,X],&custom)]);
    emit("tilt-bounds",[tilt_within(0.025,4.,&custom),tilt_within(-0.026,4.,&custom),tilt_within(f64::NAN,4.,&custom)]
        .map(|x| if x {1.} else {0.}));
    report("line-unit-small",Line::new(X,v(1e-300,0.,0.)),line);
    report("line-unit-zero",Line::new(X,O),line);
    report("line-from-points",line_through_points(X,v(4.,3.,0.),&tol),line);
    report("line-close-points",line_through_points(O,v(tol.linear,0.,0.),&tol),line);
    report("line-nonfinite",Line::new(O,v(f64::NAN,0.,0.)),line);
    report("frame-from-axis",Plane::from_axes(v(1.,2.,3.),v(3.,0.,0.),v(4.,-2.,1.)),plane);
    report("frame-axis-parallel",Plane::from_axes(O,X,-X),plane);
    report("frame-from-normal",Plane::from_normal(X,Y),plane);
    report("frame-from-reference",Plane::new(O,v(0.,0.,2.),v(3.,0.,1.)),plane);
    report("frame-reference-along",Plane::new(O,Z,v(0.,0.,4.)),plane);
    report("centroid-two",centroid(&[O,v(2.,4.,6.)]),point);
    report("centroid-one",centroid(&[O]),point);
    report("nearest-tie",nearest_point(&[X,-X,v(0.,5.,0.)],O),|(i,d)| vec![i as f64,d]);
    report("nearest-empty",nearest_point(&[],O),|(i,d)| vec![i as f64,d]);
}

fn main() {
    let model=Tolerances::of_model(&Kernel::default());
    plane_intersections(model);
    lines_and_frames(model);
    direct(model);
}
