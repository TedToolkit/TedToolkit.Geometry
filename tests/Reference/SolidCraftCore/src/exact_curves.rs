// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::eval::CurveEval;
use solidcore_ops::eval_curve::ExactCurve;
use solidcore_record::brep::{Curve, Frame, Surface};
use std::f64::consts::{PI, TAU};

const O: [f64;3] = [0.;3];
const X: [f64;3] = [1.,0.,0.];
const Y: [f64;3] = [0.,1.,0.];
const Z: [f64;3] = [0.,0.,1.];

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn fraction(key: &str, curve: &Curve, start: f64, end: f64, t: f64) {
    let Ok(curve) = ExactCurve::new(curve) else {
        emit(key, [-1.]);
        return;
    };
    let linear = if curve.is_linear() { 1. } else { 0. };
    if let Some((p, d)) = curve.at([start, end], t) {
        emit(key, [1., linear, p.x, p.y, p.z, d.x, d.y, d.z]);
    } else {
        emit(key, [0., linear]);
    }
}

fn geometry(key: &str, curve: &Curve, t: f64) {
    let native = CurveEval::new(&solidcore_convert::curve(curve).unwrap()).unwrap();
    if let Some(jet) = native.jet(t) {
        emit(key, [1.].into_iter().chain(jet.point.to_array()).chain(jet.tangent.to_array()).chain(jet.curvature.to_array()));
    } else {
        emit(key, [0.]);
    }
}

fn analytic() {
    let line = Curve::Line { start:[1.,2.,3.], end:[3.,5.,4.] };
    let point = Curve::Line { start:X, end:X };
    let overflow = Curve::Line { start:[f64::MAX,0.,0.], end:[-f64::MAX,0.,0.] };
    let circle = Curve::Circle { frame:Frame { origin:[1.,2.,3.], x_axis:Y, y_axis:Z }, radius:2. };
    let ellipse = Curve::Ellipse { frame:Frame { origin:[1.,2.,3.], x_axis:Y, y_axis:Z }, radii:[4.,2.] };
    for (key, c, start, end, t) in [
        ("line-extrapolate",&line,-1.,3.,0.75),
        ("line-reversed",&line,3.,-1.,0.25),
        ("line-stationary",&point,0.,1.,0.5),
        ("line-overflow",&overflow,0.,1.,0.),
        ("line-zero-range",&line,1.,1.,0.5),
        ("line-infinite-range",&line,0.,f64::INFINITY,0.5),
        ("line-negative-fraction",&line,0.,1.,-0.1),
        ("line-fraction-nan",&line,0.,1.,f64::NAN),
        ("circle-beyond-turn",&circle,TAU,2.*TAU,0.25),
        ("circle-reversed",&circle,PI,-PI,0.25),
        ("ellipse-negative",&ellipse,-PI,0.,0.5),
    ] {
        fraction(key,c,start,end,t);
    }
    geometry("geometry-line",&line,1.25);
    geometry("geometry-stationary",&point,0.5);
    geometry("geometry-circle",&circle,PI*0.25);
    geometry("geometry-ellipse",&ellipse,PI*0.25);
}

fn splines() {
    let corners = Curve::Polyline { points:vec![O,[2.,0.,0.],[2.,3.,0.]] };
    let zero = Curve::Polyline { points:vec![O,O,X] };
    let clamped = vec![0.,0.,0.,1.,1.,1.];
    let polynomial = Curve::Spline { knots:clamped.clone(), points:vec![O,[1.,2.,0.],[3.,1.,0.]] };
    let linear = Curve::Spline { knots:vec![0.,0.,1.,1.], points:vec![O,[2.,1.,0.]] };
    let sloped = Curve::Spline { knots:vec![0.,0.,0.5,1.,1.], points:vec![O,X,[1.,1.,0.]] };
    let open = Curve::Spline { knots:vec![0.,1.,2.,3.,4.,5.,6.], points:vec![O,[1.,2.,0.],[3.,1.,0.],[5.,4.,0.]] };
    let rational = Curve::RationalSpline { knots:clamped, homogeneous:vec![[0.,0.,0.,1.],[0.5,1.,0.,0.5],[3.,1.,0.,1.]] };
    let rational_line = Curve::RationalSpline { knots:vec![0.,0.,1.,1.], homogeneous:vec![[0.,0.,0.,1.],[1.,0.,0.,2.]] };
    let pole = Curve::RationalSpline { knots:vec![0.,0.,1.,1.], homogeneous:vec![[0.,0.,0.,1.],[1.,0.,0.,-1.]] };
    let high = Curve::Spline { knots:std::iter::repeat_n(0.,18).chain(std::iter::repeat_n(1.,18)).collect(), points:vec![O;18] };
    for (key,c,a,b,t) in [
        ("polyline-joint",&corners,0.,2.,0.5),
        ("polyline-terminal",&corners,0.,2.,1.),
        ("polyline-before",&corners,-2.,-1.,0.75),
        ("polyline-after",&corners,3.,4.,0.75),
        ("polyline-reversed-at-joint",&corners,2.,0.,0.5),
        ("polyline-stationary",&zero,0.,1.,0.5),
        ("spline-internal",&polynomial,0.,1.,0.4),
        ("spline-reversed",&polynomial,0.9,0.1,0.6),
        ("spline-continued",&polynomial,1.,2.,0.5),
        ("spline-two-controls",&linear,0.,1.,0.25),
        ("spline-three-controls",&sloped,0.,1.,0.5),
        ("spline-open",&open,0.,6.,0.125),
        ("spline-degree-limit",&high,0.,1.,0.4),
        ("rational-internal",&rational,0.,1.,0.4),
        ("rational-continued",&rational,1.,2.,0.5),
        ("rational-two-controls",&rational_line,0.,1.,0.25),
        ("rational-negative-continuation",&rational_line,-3.,-1.5,0.5),
        ("rational-pole",&pole,0.,1.,0.5),
    ] {
        fraction(key,c,a,b,t);
    }
    geometry("geometry-polyline",&corners,1.);
    geometry("geometry-spline",&polynomial,0.4);
    geometry("geometry-spline-continued",&polynomial,1.5);
    geometry("geometry-spline-rounded-end",&polynomial,1. + 5e-10);
    geometry("geometry-rational",&rational,0.4);
    geometry("geometry-rational-continued",&rational,1.5);
    geometry("geometry-rational-negative-continuation",&rational_line,-2.);
    geometry("geometry-pole",&pole,0.5);
}

fn intersections() {
    let xy = Surface::Plane { origin:O, u_axis:X, v_axis:Y };
    let xz = Surface::Plane { origin:O, u_axis:X, v_axis:Z };
    let guide = Curve::Spline { knots:vec![0.,0.,0.,1.,1.,1.], points:vec![[0.,0.1,0.15],[1.,1.,-0.1],[3.,0.2,0.4]] };
    let trace = |a:Surface,b:Surface, leader:Curve| Curve::SurfaceIntersection {
        surfaces:[Box::new(a),Box::new(b)], leader:Box::new(leader), tolerance:1e-7,
    };
    let planes = trace(xy.clone(),xz.clone(),guide.clone());
    let tangent = trace(xy.clone(),xy.clone(),guide);
    let unsupported = trace(xy.clone(),xz,Curve::Line { start:O,end:X });
    let sphere = Surface::Sphere { frame:Frame { origin:O,x_axis:X,y_axis:Y }, radius:2. };
    let circular_guide = Curve::Polyline { points:vec![[2.1,-0.5,0.1],[2.1,0.5,0.1]] };
    let circular = trace(sphere,xy,circular_guide);
    for (key,c,a,b,t) in [
        ("trace-planes",&planes,0.,1.,0.43),
        ("trace-reversed",&planes,0.8,0.2,0.35),
        ("trace-continued",&planes,1.,1.2,0.4),
        ("trace-tangent",&tangent,0.,1.,0.4),
        ("trace-invalid-leader",&unsupported,0.,1.,0.4),
        ("trace-circle",&circular,0.,1.,0.67),
    ] {
        fraction(key,c,a,b,t);
    }
    geometry("geometry-trace-planes",&planes,0.43);
    geometry("geometry-trace-circle",&circular,0.67);
    geometry("geometry-trace-tangent",&tangent,0.43);
}

fn main() {
    analytic();
    splines();
    intersections();
}
