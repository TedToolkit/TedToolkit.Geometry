#![allow(dead_code)]
use ssi::{
    field::{Bern, Field, Relation, casteljau, compose, relate, roots},
    geom3::{Frame, V3},
    piece::{Piece, norm, sub},
    surface3::Surf,
};

struct Settings { resolution: f64, contact: f64 }

include!(concat!(env!("OUT_DIR"), "/ssi_monotone_sweep.rs"));
include!(concat!(env!("OUT_DIR"), "/ssi_critical_cells.rs"));
mod directed {
    use ssi::piece::{Piece, V3, cross, dot, norm, scale, sub};
    include!(concat!(env!("OUT_DIR"), "/ssi_directional.rs"));
}
mod analytic_spline_traces;
mod coincident_spline_traces;
mod higher_order_spline_traces;
mod quadratic_valley_traces;
mod spline_separation_series;
mod local_field_pair;
mod algebraic_form;
mod closed_quadric_sections;
mod algebraic_spline_pairs;
mod ssi_homogeneous_geometry;
mod ssi_analytic_shapes;
mod spline_patch_sets;
mod spline_closest_point;

fn main() {
    let identity = frame(false);
    let placed = frame(true);
    let plane = Surf::Plane { f: placed };
    let sphere = Surf::Sphere { f: identity, r: 1. };
    let cone = Surf::Cone { f: placed, r: 0.4, a: 0.35 };
    let cylinder = Surf::Cylinder { f: identity, r: 1. };
    let torus = Surf::Torus { f: identity, major: 1.4, minor: 0.45 };
    let tilted = [[-1.,-1.,-0.5,1.], [-1.,1.,0.5,2.], [1.,-1.,-0.2,1.5], [1.,1.,0.8,0.75]];
    let curved = [[-1.,-0.3,-0.5,1.], [-0.9,0.4,0.2,0.7], [0.8,-0.3,0.6,1.4], [0.8,0.4,1.,0.8]];
    let ring = (0..3).flat_map(|i| (0..2).map(move |j| {
        let [x,y,w] = [[1.,0.,1.],[1.,1.,0.5_f64.sqrt()],[0.,1.,1.]][i];
        [x,y,j as f64,w]
    })).collect::<Vec<_>>();
    emit_field("field-plane", &piece(2, 2, &tilted, placed, [false; 2]), &plane);
    emit_field("field-cylinder", &piece(3, 2, &ring, identity, [false; 2]), &cylinder);
    emit_field("field-sphere", &level(0.3, 0.8), &sphere);
    emit_field("field-tangent", &level(1., 0.8), &sphere);
    emit_field("field-cone", &piece(2, 2, &curved, placed, [false; 2]), &cone);
    emit_field("field-torus", &level(0.1, 2.), &torus);
    emit_field("field-apart", &level(2.5, 0.5), &sphere);
    emit_field("field-zero", &piece(2, 2, &[[0.,0.,0.,1.]; 4], placed, [false; 2]), &plane);

    emit_sweep("sweep-interior", &graph(&[0.2,0.4,0.7], false, false), &Surf::Plane { f: identity });
    emit_sweep("sweep-two", &graph(&[0.2,2.2,0.2], false, false), &Surf::Plane { f: identity });
    emit_sweep("sweep-v", &graph(&[0.2,2.2,0.2], true, false), &Surf::Plane { f: identity });
    emit_sweep("sweep-low", &graph(&[0.,0.], false, false), &Surf::Plane { f: identity });
    emit_sweep("sweep-high", &graph(&[1.,1.], false, false), &Surf::Plane { f: identity });
    emit_sweep("sweep-high-next", &graph(&[1.,1.], false, true), &Surf::Plane { f: identity });
    emit_sweep("sweep-apart", &level(2.5, 0.5), &sphere);
    emit_sweep("sweep-critical", &level(1., 0.8), &sphere);

    for (name, support, p) in [
        ("foot-plane", &plane, placed.world(V3::new(0.2,-0.6,0.7))),
        ("foot-cylinder-axis", &cylinder, V3::new(0.,0.,0.7)),
        ("foot-sphere-origin", &sphere, V3::new(0.,0.,0.)),
        ("foot-sphere", &sphere, V3::new(-1.2,0.6,0.8)),
        ("foot-cone", &cone, placed.world(V3::new(0.7,-0.2,1.1))),
        ("foot-apex", &cone, placed.world(V3::new(0.05,0.02,-4.))),
        ("foot-torus", &torus, V3::new(1.4,0.,0.)),
    ] {
        let q = support.foot(p);
        emit(name, &[q.x, q.y, q.z]);
    }

    for (name, coefficients) in [
        ("roots-two", &[0.1875,-0.3125,0.1875][..]), ("roots-double", &[0.25,-0.25,0.25]),
        ("roots-endpoints", &[0.,0.5,0.]), ("roots-clear", &[1.,1.,1.]), ("roots-flat", &[0.,1e-14,-1e-14]),
    ] {
        if let Some(found) = roots(coefficients, 1e-12) {
            let values: Vec<_> = std::iter::once(1.).chain(found).collect();
            emit(name, &values);
        } else {
            emit(name, &[0.]);
        }
    }
    let poly = Bern { du: 2, dv: 1, c: vec![0.3,-0.5,1.7,0.9,-1.2,0.7] };
    emit("line-u", &poly.line(0, 0.31));
    emit("line-v", &poly.line(1, 0.63));
    emit("line-reverse", &poly.along((0.9,0.78), (0.15,0.25)));
    emit("line-collapsed", &poly.along((0.15,0.25), (0.15,0.25)));
    for (name, e, u, v, c) in [
        ("divide-min-u", 0, 1, 0, [0.,1.]), ("divide-max-u", 1, 1, 0, [1.,0.]),
        ("divide-min-v", 2, 0, 1, [0.,1.]), ("divide-max-v", 3, 0, 1, [1.,0.]),
    ] {
        let full = poly.mul(&Bern { du: u, dv: v, c: c.to_vec() });
        let divided = full.divide_edge(e);
        emit(name, &divided.c);
    }
    emit_critical_cases();
    emit_topology_cases();
    emit_directional_cases();
    analytic_spline_traces::run().expect("trace bounded analytic pairs");
    coincident_spline_traces::run().expect("trace coincident spline regions");
    higher_order_spline_traces::run().expect("trace higher-order spline contact");
    quadratic_valley_traces::run().expect("trace quadratic valleys");
    spline_separation_series::run();
    local_field_pair::run().expect("trace pairs using a local field");
    algebraic_form::run();
    closed_quadric_sections::run();
    algebraic_spline_pairs::run();
    ssi_homogeneous_geometry::run();
    ssi_analytic_shapes::run();
    spline_patch_sets::run();
    spline_closest_point::run();
}

fn emit_field(name: &str, piece: &Piece, support: &Surf) {
    let (g, scale) = compose(piece, support).expect("analytic equation");
    let relation = match relate(piece, support) { Relation::Unknown => 0., Relation::On => 1., Relation::Apart => 2. };
    let values: Vec<_> = [g.du as f64, g.dv as f64, relation].into_iter()
        .chain(g.c.iter().map(|c| if scale > 0. { c / scale } else { *c })).collect();
    emit(name, &values);
}

fn emit_sweep(name: &str, piece: &Piece, support: &Surf) {
    let (g, scale) = compose(piece, support).expect("analytic equation");
    let clear = scale * 1e-14;
    if g.one_sign(clear) {
        emit(name, &[1., 0.]);
        return;
    }
    let Some(cross) = (0..2).rev().find(|&d| g.derivative(d).one_sign(clear)) else {
        emit(name, &[0., 0.]);
        return;
    };
    let dir = 1 - cross;
    let cell = Cell {
        s0: 0., s1: 1., t0: 0., t1: 1., g, depth: 0, free: false, open: None,
        scale, dscale: scale, divided: false,
    };
    let mut sections = Vec::new();
    sweep_cell(piece, &cell, dir, clear, &mut sections);
    let mut values = vec![1., sections.len() as f64];
    for section in sections {
        values.push(dir as f64);
        for f in [0., 0.29, 0.73, 1.] {
            let (s, t) = section.at(section.x0 + f * (section.x1 - section.x0));
            values.extend([-2. + 5. * s, 2. + 3. * t]);
        }
    }
    emit(name, &values);
}

fn frame(placed: bool) -> Frame {
    if placed {
        Frame { o: V3::new(1.,-2.,3.), z: V3::new(1.,0.,0.), x: V3::new(0.,1.,0.) }
    } else {
        Frame { o: V3::new(0.,0.,0.), z: V3::new(0.,0.,1.), x: V3::new(1.,0.,0.) }
    }
}

fn piece(u: usize, v: usize, controls: &[[f64; 4]], f: Frame, above: [bool; 2]) -> Piece {
    let h = controls.iter().map(|&[x,y,z,w]| {
        let p = f.world(V3::new(x,y,z));
        [p.x*w,p.y*w,p.z*w,w]
    }).collect();
    Piece::new(0, -2., 3., 2., 5., u - 1, v - 1, h, above)
}

fn level(z: f64, size: f64) -> Piece {
    piece(2,2,&[[-size,-size,z,1.],[-size,size,z,1.],[size,-size,z,1.],[size,size,z,1.]], frame(false), [false; 2])
}

fn graph(heights: &[f64], transpose: bool, next: bool) -> Piece {
    let (u,v) = if transpose { (2, heights.len()) } else { (heights.len(), 2) };
    let mut controls = Vec::new();
    for i in 0..u {
        for j in 0..v {
            let value = if transpose { i as f64 - heights[j] } else { j as f64 - heights[i] };
            controls.push([i as f64 / (u-1) as f64, j as f64 / (v-1) as f64, value, 1.]);
        }
    }
    piece(u, v, &controls, frame(false), [false, next])
}

fn emit(name: &str, values: &[f64]) {
    print!("{name}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn emit_critical_cases() {
    for (name, g) in [
        ("critical-minimum", quadric(0.3,0.65,1.,2.,0.5,0.)),
        ("critical-maximum", quadric(0.4,0.55,-1.,-1.5,0.3,0.)),
        ("critical-saddle", quadric(0.4,0.55,1.,-1.5,0.3,0.)),
        ("critical-free", quadric(1.4,0.5,1.,1.,0.,-0.1)),
        ("critical-corner", quadric(0.,1.,1.,3.,-0.5,0.)),
        ("critical-degenerate", quadric(0.4,0.55,1.,0.,0.,0.)),
    ] {
        match critical_claiming(&g, 1., false) {
            Inside::Unknown => emit(name, &[0.]),
            Inside::Free => emit(name, &[1.]),
            Inside::One(c) => {
                let (a,b,d) = c.hessian;
                let kind = if c.index < 0 { 4. } else if a > 0. { 2. } else { 3. };
                emit(name, &[kind, c.s, c.t, a, b, d]);
            }
        }
    }
}

fn emit_topology_cases() {
    let plane = Surf::Plane { f: frame(false) };
    for (name, g) in [
        ("topology-bowl-touch", quadric(0.5,0.5,1.,1.,0.,0.)),
        ("topology-corner-touch", quadric(0.,1.,1.,3.,-0.5,0.)),
        ("topology-loop", quadric(0.5,0.5,1.,1.,0.,-0.09)),
        ("topology-separated", quadric(0.5,0.5,1.,1.,0.,0.08)),
        ("topology-saddle", Bern { du: 1, dv: 1, c: vec![0.195,-0.105,-0.455,0.245] }),
    ] {
        let piece = height_piece(&g);
        let (g, scale) = compose(&piece, &plane).expect("compose plane field");
        let cell = whole(g, scale);
        let Inside::One(c) = critical_claiming(&cell.g, scale, false) else { panic!("missing critical point for {name}") };
        let settings = Settings { resolution: 1e-6, contact: 1e-6 };
        let mut values = vec![c.s,c.t];
        match contact(&piece, &cell, &c, &Field::Analytic(&plane), CLEAR * scale, &settings) {
            Contact::Apart => values.push(0.),
            Contact::Touch => values.push(1.),
            Contact::Crossing => {
                values.push(2.);
                let mut found = Found::default();
                let mut stack = Vec::new();
                crossing(&piece, &cell, &c, &settings, CLEAR * scale, &mut found, &mut stack);
                let exits = &found.crossings[0].1;
                values.push(exits.len() as f64);
                for &(s,t) in exits { values.extend([s,t]); }
            }
            Contact::Open => values.push(3.),
        }
        emit(name, &values);
    }
    let quotient = Bern { du: 1, dv: 1, c: vec![-0.4,0.6,0.1,1.1] };
    let factor = Bern { du: 2, dv: 0, c: vec![0.,0.,1.] };
    let linear = Bern { du: 1, dv: 1, c: vec![-0.75,0.25,0.25,1.25] };
    let corner = Bern { du: 1, dv: 1, c: vec![0.,0.,0.,1.] };
    for (name, g) in [
        ("topology-repeated-edge", quotient.mul(&factor)),
        ("topology-two-edges", linear.mul(&corner)),
    ] {
        let piece = height_piece(&g);
        let (g, scale) = compose(&piece, &plane).expect("compose boundary field");
        let divided = zero_edges(&piece, &whole(g, scale), 0.).expect("detect exact zero edges");
        let mut values = vec![divided.tangents.len() as f64, divided.crossings.len() as f64, divided.meets.len() as f64];
        for (s,t) in divided.meets { values.extend([s,t]); }
        emit(name, &values);
    }
}

fn whole(g: Bern, scale: f64) -> Cell {
    Cell {
        s0: 0., s1: 1., t0: 0., t1: 1., g, depth: 0, free: false, open: None, scale, dscale: scale, divided: false,
    }
}

fn quadric(s: f64, t: f64, uu: f64, vv: f64, uv: f64, level: f64) -> Bern {
    let square = [0.,0.,1.];
    let unit = [0.,0.5,1.];
    let mut c = Vec::new();
    for i in 0..3 {
        for j in 0..3 {
            c.push(uu * (square[i] - 2. * s * unit[i] + s*s)
                + vv * (square[j] - 2. * t * unit[j] + t*t)
                + uv * (unit[i] - s) * (unit[j] - t) + level);
        }
    }
    Bern { du: 2, dv: 2, c }
}

fn height_piece(g: &Bern) -> Piece {
    let mut controls = Vec::new();
    for i in 0..=g.du {
        for j in 0..=g.dv {
            controls.push([i as f64 / g.du as f64, j as f64 / g.dv as f64, g.c[i*(g.dv+1)+j], 1.]);
        }
    }
    piece(g.du + 1, g.dv + 1, &controls, frame(false), [false; 2])
}

fn emit_directional_cases() {
    let tilted = height_piece(&Bern { du: 1, dv: 1, c: vec![0.2,0.1,0.5,0.4] });
    let flat = height_piece(&Bern { du: 1, dv: 1, c: vec![0.2; 4] });
    let cone_controls: Vec<[f64; 4]> = (0..3).flat_map(|i| (0..2).map(move |j| {
        let [x,y,w] = [[1.,0.,1.],[1.,1.,0.5_f64.sqrt()],[0.,1.,1.]][i];
        [x,y,j as f64,w]
    })).collect();
    let rational = piece(3, 2, &cone_controls, frame(false), [false; 2]);
    for (name, patch, origin, direction, seed) in [
        ("direction-plane", &tilted, [0.7,0.3,-0.4], [0.,0.,2.], (0.5,0.5,0.)),
        ("direction-extended", &tilted, [1.25,-0.1,0.37], [0.,0.,1.], (0.5,0.5,0.)),
        ("direction-parallel", &flat, [0.1,0.1,0.22], [1.,0.,0.], (0.5,0.5,0.)),
        ("direction-rational", &rational, [2.,0.4,0.45], [-2.,0.,0.], (0.3,0.45,0.)),
    ] {
        if let Some((u,v,l)) = directed::ray(patch, direction, origin, seed) {
            let [x,y,z] = patch.evaluate(u,v).point;
            emit(name, &[1.,u,v,l,x,y,z]);
        } else {
            emit(name, &[0.]);
        }
    }
    let source = height_piece(&Bern { du: 1, dv: 1, c: vec![0.; 4] });
    let target = height_piece(&Bern { du: 1, dv: 1, c: vec![-0.65,0.35,-0.65,0.35] });
    for (name, start) in [("direction-refine-near", (0.3,0.65004)), ("direction-refine-far", (0.3,0.652))] {
        let (u,v) = directed::polish(&source, &target, [0.,0.,1.], start);
        emit(name, &[u,v]);
    }
}
