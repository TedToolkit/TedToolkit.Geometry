// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts open and closed cases from SolidCore's develop/contour.rs regressions.

use std::f64::consts::{FRAC_PI_2,PI,TAU};
use serde_json::{Value,json};
use solidcore_ops::develop::{offset_closed_contour,offset_contour};
use solidcore_record::{Seg2,Vec2};

fn v(x: f64,y: f64) -> Vec2 { Vec2::new(x,y) }
fn p(point: Vec2) -> [f64;2] { [point.x,point.y] }
fn line(a: Vec2,b: Vec2) -> Seg2 { Seg2::Line {a,b} }
fn arc(center: Vec2,radius: f64,start: f64,sweep: f64) -> Seg2 { Seg2::Arc {center,radius,start,sweep} }

fn encode(segments: &[Seg2]) -> Vec<Value> {
    segments.iter().map(|s| match *s {
        Seg2::Line {a,b} => json!(["line",p(a),p(b)]),
        Seg2::Arc {center,radius,start,sweep} => json!(["arc",p(center),radius,start,sweep]),
        Seg2::Cubic {p0,p1,p2,p3} => json!(["cubic",p(p0),p(p1),p(p2),p(p3)]),
        _ => unreachable!(),
    }).collect()
}

fn emit(key: &str, segments: &[Seg2], depth: f64, thickness: f64, left: bool, closed: bool) {
    let smooth = 1e-6;
    let offset = if closed { offset_closed_contour(segments,depth,thickness,left,smooth) }
        else { offset_contour(segments,depth,thickness,left,smooth) };
    let result = match offset {
        Ok(profile) => json!({"segments":encode(&profile)}),
        Err(error) => json!({"refusal":format!("{error:?}")}),
    };
    println!("record\t{key}\t{}",json!({"segments":encode(segments),"depth":depth,"thickness":thickness,
        "left":left,"closed":closed,"smooth":smooth,"result":result}));
}

fn main() {
    let o = v(0.,0.);
    let l = [line(o,v(10.,0.)),line(v(10.,0.),v(10.,10.))];
    emit("sharp-line-joint",&l,1.,2.,false,false);
    emit("zero-depth",&l,0.,2.,false,false);
    emit("flip-material-side",&l,1.,2.,true,false);
    emit("turns-back",&[line(o,v(10.,0.)),line(v(10.,0.),o)],1.,2.,false,false);
    emit("zero-length",&[line(o,o)],1.,2.,false,false);
    emit("line-too-short",&[line(o,v(1.,0.)),line(v(1.,0.),v(1.,10.))],2.,2.,false,false);
    emit("inward-thickness",&[arc(o,1.5,0.,-FRAC_PI_2)],0.4,2.,false,false);
    let open = [line(o,v(10.,0.)),arc(o,10.,0.,FRAC_PI_2)];
    emit("line-and-circle",&open,1.,2.,false,false);
    emit("shifted-corners-miss",&open,7.,2.,false,false);
    let quarter = [arc(o,10.,0.,FRAC_PI_2),line(v(0.,10.),o),line(o,v(10.,0.))];
    emit("closed-quarter-inward",&quarter,1.,0.,false,true);
    emit("closed-quarter-outward",&quarter,1.,0.,true,true);
    let k = 6f64.atan2(8.);
    let clipped = [arc(o,10.,-k,PI+2.*k),line(v(-8.,-6.),v(8.,-6.))];
    emit("long-arc-cut-short",&clipped,7.875,0.,false,true);
    emit("arc-collapses-at-tangency",&clipped,8.,0.,false,true);
    let k = 3f64.atan2(4.);
    let lens = [arc(v(0.,3.),5.,-PI+k,PI-2.*k),arc(v(0.,-3.),5.,k,PI-2.*k)];
    emit("closed-circular-lens",&lens,1.,0.,false,true);
    emit("closed-full-turn",&[arc(o,10.,0.,TAU)],1.,0.,false,true);
    let cubic = [Seg2::Cubic {p0:o,p1:v(2.,3.),p2:v(4.,-1.),p3:v(8.,1.)}];
    emit("retained-free-form",&cubic,0.5,2.,false,false);
}
