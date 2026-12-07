// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the pinned flat-sheet contact and tear-slit queries.

use serde_json::{Value,json};
use solidcore_ops::develop::{overlap_across,shared_edge_ways,tear_slit,zone_middle,zones_cross};
use solidcore_record::{Loop2,Region2,Seg2,Vec2,develop::{Anchor,Rigid2,Zone}};

fn v(x: f64,y: f64) -> Vec2 { Vec2::new(x,y) }
fn p(a: Vec2) -> [f64;2] { [a.x,a.y] }

fn rectangle(x0: f64,y0: f64,x1: f64,y1: f64) -> Region2 {
    Region2 { outer:Loop2::polygon(&[v(x0,y0),v(x1,y0),v(x1,y1),v(x0,y1)]),holes:vec![] }
}

fn encode_loop(loop_: &Loop2) -> Value {
    json!(loop_.segs.iter().map(|s| match *s {
        Seg2::Line {a,b} => json!(["line",p(a),p(b)]),
        Seg2::Arc {center,radius,start,sweep} => json!(["arc",p(center),radius,start,sweep]),
        Seg2::Cubic {p0,p1,p2,p3} => json!(["cubic",p(p0),p(p1),p(p2),p(p3)]),
        _ => unreachable!(),
    }).collect::<Vec<_>>())
}

fn encode_region(region: &Region2) -> Value {
    json!({"outer":encode_loop(&region.outer),"holes":region.holes.iter().map(encode_loop).collect::<Vec<_>>()})
}

fn slit(key: &str, from: Vec2, toward: Vec2, depth: f64, anchor: &Anchor, at: f64, outline: &Loop2, place: &Rigid2) {
    let result = tear_slit(from,toward,depth,anchor,at,outline,place).map(|s| s.map(p));
    let observation = json!({"from":p(from),"toward":p(toward),"depth":depth,"along":at,
        "anchor":{"panel":anchor.panel,"origin":p(anchor.origin),"direction":p(anchor.dir)},
        "outline":encode_loop(outline),"place":[place.cos,place.sin,place.shift.x,place.shift.y],"result":result});
    println!("record\t{key}\t{observation}");
}

fn zone(near: [Vec2;2], far: [Vec2;2]) -> Zone {
    Zone { joint:0,region:rectangle(0.,0.,10.,5.),near,far,panels:[0,1] }
}

fn encode_zone(zone: &Zone) -> Value { json!({"near":zone.near.map(p),"far":zone.far.map(p)}) }

fn contacts(key: &str, first: &Region2, second: &Region2, common: &[Region2], bend: &Zone, other: &Zone) {
    let output = json!({"center":p(zone_middle(bend)),"crosses":zones_cross(bend,other),
        "overlap":overlap_across(first,common,bend),"shared":shared_edge_ways(first,second,bend)});
    let observation = json!({"first":encode_region(first),"second":encode_region(second),
        "common":common.iter().map(encode_region).collect::<Vec<_>>(),"bend":encode_zone(bend),"other":encode_zone(other),"result":output});
    println!("record\t{key}\t{observation}");
}

fn main() {
    let end = Anchor { panel:1, origin:v(0.,0.),dir:v(1.,0.) };
    let placement = Rigid2 { cos:1.,sin:0.,shift:v(0.,5.) };
    let turned = Rigid2 { cos:0.6,sin:0.8,shift:v(1.25,-3.5) };
    let outline = rectangle(0.,0.,30.,20.).outer;
    slit("slit-at-last-corner",v(30.,0.),v(30.,5.),2.,&end,30.,&outline,&placement);
    slit("slit-at-first-corner",v(0.,0.),v(0.,5.),1.5,&end,0.,&outline,&placement);
    slit("slit-rotated-placement",v(17.,-9.),v(14.,-5.),0.75,&end,30.,&outline,&turned);
    slit("slit-missing-corner",v(12.,0.),v(12.,5.),2.,&end,12.,&outline,&placement);
    slit("slit-degenerate-end",v(30.,0.),v(30.,0.),2.,&end,30.,&outline,&placement);
    slit("slit-past-last-corner",v(30.,26.),v(30.,27.),2.,&end,30.,&outline,&placement);
    slit("slit-zero-depth",v(30.,0.),v(30.,5.),0.,&end,30.,&outline,&placement);
    slit("slit-on-end-tolerance",v(30.,0.),v(30.,5.),1.,&end,30.+5e-10,&outline,&placement);

    let upright = zone([v(0.,0.),v(10.,0.)],[v(0.,5.),v(10.,5.)]);
    let cross = zone([v(5.,0.),v(5.,10.)],[v(7.,0.),v(7.,10.)]);
    let parallel = zone([v(5.,0.),v(15.,1e-8)],[v(5.,2.),v(15.,2.+1e-8)]);
    let degenerate = zone([v(0.,0.),v(0.,0.)],[v(0.,5.),v(10.,5.)]);
    let upper = rectangle(0.,6.,10.,20.);
    contacts("upper-overlap",&upper,&rectangle(1.,9.,5.,15.),&[rectangle(1.,9.,5.,15.)],&upright,&cross);
    contacts("lower-overlap",&rectangle(0.,-20.,10.,-2.),&rectangle(1.,-9.,5.,-5.),&[rectangle(1.,-9.,5.,-5.)],&upright,&parallel);
    contacts("shared-along",&upper,&rectangle(3.,20.,9.,28.),&[],&upright,&parallel);
    contacts("shared-across",&upper,&rectangle(10.,12.,11.,18.),&[],&upright,&cross);
    contacts("degenerate-bend",&upper,&rectangle(10.,12.,11.,18.),&[],&degenerate,&cross);
    let circle = Region2 { outer:Loop2::circle(v(0.,15.),5.),holes:vec![] };
    let common = Region2 { outer:Loop2::circle(v(0.,17.),3.),holes:vec![] };
    contacts("circular-overlap",&circle,&common,&[common.clone()],&upright,&cross);
    let curved = Region2 { outer:Loop2 { segs:vec![Seg2::Line { a:v(0.,0.),b:v(10.,0.) },
        Seg2::Cubic {p0:v(10.,0.),p1:v(10.,20.),p2:v(0.,20.),p3:v(0.,0.)}] },holes:vec![] };
    let inset = rectangle(4.,7.,7.,9.);
    contacts("cubic-extremum",&curved,&inset,&[inset.clone()],&upright,&cross);
}
