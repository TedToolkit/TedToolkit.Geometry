use std::f64::consts::{PI, TAU};
use solidcore::{Kernel, eval::Frame, geom::extent1d::Extent1d, math::Vec2, prism::{
    profile::{Seg2, curve_on_frame, rational_curve, tapered_flange_ends},
    read::{PlanarPiece, Run, parallel_curves, planar_curves},
}};
use solidcore_ops::{make_box, prism::{self, fitted_loop}};
use solidcore_record::Plane;

const XY: Frame = Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
const TARGET: Frame = Frame { origin: [1., -2., 5.], ..XY };
const TOL: f64 = 1e-6;

pub(super) fn run() {
    let hex = ring(6);
    let sixteen = ring(16);
    let reversed: Vec<_> = sixteen.iter().rev().copied().collect();
    let twice = [sixteen.as_slice(), &sixteen].concat();
    let uneven = (0..16).map(|i| {
        let t = if i == 0 { 0. } else { 0.7 + (f64::from(i) - 1.) * (TAU - 0.7) / 15. };
        p(t.cos() * 10., t.sin() * 10.)
    }).collect::<Vec<_>>();
    let mut moved = sixteen.clone();
    moved[4].y += 5e-5;
    let mut square = square_nodes();
    let joined = square.clone();
    square[7].x += 0.001;
    let clamped = [p(0.,0.),p(2.,0.),p(1.,0.),p(1.,3.),p(0.,3.)];
    for (name, points, tol) in [
        ("hexagon", hex.as_slice(), 1.), ("tight-circle", sixteen.as_slice(), 0.001), ("circle", sixteen.as_slice(), 0.2),
        ("reversed-circle", reversed.as_slice(), 0.2), ("double-winding", twice.as_slice(), 0.2),
        ("uneven-circle", uneven.as_slice(), 2.), ("deviant-node", moved.as_slice(), 0.2),
        ("joined-square", joined.as_slice(), 1.), ("square-corner", square.as_slice(), 1.),
        ("clamped-join", &clamped, 1.), ("empty", &[], 1.),
    ] {
        let points: Vec<_> = points.iter().map(|p| solidcore_record::Vec2::new(p.x,p.y)).collect();
        let fitted = fitted_loop(&points, tol, 1e-6).unwrap();
        let mut values = vec![fitted.segs.len() as f64];
        for s in fitted.segs {
            match s {
                solidcore_record::Seg2::Line { a, b } => values.extend([0., a.x, a.y, b.x, b.y]),
                solidcore_record::Seg2::Arc { center, radius, start, sweep } =>
                    values.extend([1.,center.x,center.y,radius,start,sweep]),
                _ => unreachable!(),
            }
        }
        super::row(&format!("profile-fit-{name}"), values);
    }
    super::row("profile-fit-flange", [(8., 2., 0.), (8., 2., 5.), (8., 2., -5.), (0., 3., 25.)]
        .into_iter().flat_map(|(inside,thickness,slope)| {
            let (a,b) = tapered_flange_ends(inside,thickness,slope); [a,b]
        }));

    let kernel = Kernel::default();
    for (name, segment) in [
        ("line", Seg2::Line { a: p(-2.,1.), b: p(4.,3.) }),
        ("circle", Seg2::Arc { center: p(2.,3.), radius: 4., start: 0.37, sweep: TAU }),
        ("arc", Seg2::Arc { center: p(-2.,3.), radius: 2., start: 0.1, sweep: -PI / 3. }),
    ] {
        let curve = curve_on_frame(&kernel, &XY, 4., &segment).unwrap();
        let interval = curve.natural_interval();
        project(name, &kernel, &curve, interval, true, false, 0.);
    }
    let knots = [2.,2.,2.,2.,3.,3.,3.,5.,5.,5.,5.];
    let control = |tilted| {
        [[0.,0.],[0.5,1.],[1.,1.25],[2.,0.5],[3.,1.],[3.5,0.7],[4.,0.]].into_iter().enumerate().map(|(i,[x,y])| {
            let w = [2.,1.5,2.4,1.2,1.8,1.6,2.][i];
            let z = if tilted { 4. + y * 0.6 } else { 4. };
            [x*w, y*w, z*w, w]
        }).collect::<Vec<_>>()
    };
    let flat = rational_curve(&knots, &control(false)).unwrap();
    let tilted = rational_curve(&knots, &control(true)).unwrap();
    let trim = Extent1d::from_min_max(2.24,4.8);
    project("flat-spline", &kernel, &flat, trim, true, true, 0.);
    project("reversed-spline", &kernel, &flat, trim, false, true, 0.);
    project("tilted-spline", &kernel, &tilted, trim, true, false, 0.);
    project("tilted-parallel-refusal", &kernel, &tilted, trim, true, true, 0.);
    project("end-gap", &kernel, &flat, trim, true, true, 0.002);
    match rational_curve(&[0.,0.,0.,1.,1.,1.], &[[0.,0.,4.,1.],[1e-13,3e-13,4e-13,1e-13],[3.,1.,4.,1.]]) {
        Ok(low) => project("low-weight", &kernel, &low, low.natural_interval(), true, true, 0.),
        Err(_) => super::row("planar-read-low-weight", [0.]),
    }

    let body = make_box([0.,0.,0.],[4.,3.,2.]).unwrap();
    let (record, order) = body.to_record().unwrap();
    let classified: Vec<_> = record.edges.iter().enumerate().map(|(i,e)| {
        let [x,y,z] = record.vertices[e.vertices[0] as usize].point;
        let [xx,_,zz] = record.vertices[e.vertices[1] as usize].point;
        (i, (xx-x).abs() > 1. && y == 0. && z == 0., (zz-z).abs() > 1. && y == 0. && x == 0.)
    }).collect();
    let horizontal = classified.iter().find(|r| r.1).unwrap().0;
    let vertical = classified.iter().find(|r| r.2).unwrap().0;
    let read = prism::planar_edges(&body, &order, &Plane::XY, &[vertical, horizontal, vertical]).unwrap();
    let invalid = prism::planar_edges(&body, &order, &Plane::XY, &[record.edges.len()]).is_err();
    let mut values = vec![read.tolerance.unwrap(), f64::from(invalid)];
    for result in read.pieces {
        match result.unwrap().as_slice() {
            [prism::PlanarPiece::Seg(solidcore_record::Seg2::Line { a,b })] =>
                values.extend([0.,a.x.min(b.x),a.y.min(b.y),a.x.max(b.x),a.y.max(b.y)]),
            [prism::PlanarPiece::Spline(s)] =>
                values.extend([2.,s.degree as f64,s.points[0].x,s.points[0].y,s.points[1].x,s.points[1].y]),
            _ => unreachable!(),
        }
    }
    super::row("planar-read-box-batch",values);
}

fn project(name:&str, kernel:&Kernel, curve:&solidcore::curve::curve::Curve, interval:Extent1d,
    forward:bool, parallel:bool, gap:f64) {
    let parameters = if forward { [interval.min(),interval.max()] } else { [interval.max(),interval.min()] };
    let mut ends = parameters.map(|t| curve.evaluate_point(kernel,t).unwrap());
    ends[0].x += gap;
    let run = Run { curve, interval, forward, ends };
    let mut work = 262_144;
    let read = if parallel { parallel_curves(kernel,&run,&TARGET,TOL,&mut work) }
               else { planar_curves(kernel,&run,&TARGET,TOL,&mut work) };
    let mut values = vec![0.];
    if let Some(pieces) = read {
        match pieces.as_slice() {
            [PlanarPiece::Seg(Seg2::Line {a,b})] => values = vec![1.,0.,a.x,a.y,b.x,b.y],
            [PlanarPiece::Seg(Seg2::Arc {center,radius,start,sweep})] =>
                values = vec![1.,1.,center.x,center.y,*radius,*start,*sweep],
            [PlanarPiece::Spline(s)] => {
                values = vec![1.,2.,s.degree as f64,s.points.len() as f64,s.weights.len() as f64];
                values.extend(&s.knots);
                values.extend(s.points.iter().flat_map(|p| [p.x,p.y]));
                values.extend(&s.weights);
            }
            _ => unreachable!(),
        }
    }
    super::row(&format!("planar-read-{name}"), values);
}
fn p(x:f64,y:f64)->Vec2 { Vec2::new(x,y) }
fn ring(n:i32)->Vec<Vec2> {
    (0..n).map(|i| { let t=f64::from(i)*TAU/f64::from(n); p(t.cos()*10.,t.sin()*10.) }).collect()
}
fn square_nodes()->Vec<Vec2> {
    let mut nodes = Vec::new();
    let vertices = [p(0.,0.),p(10.,0.),p(10.,10.),p(0.,10.)];
    for (a,b) in vertices.iter().zip(vertices.iter().cycle().skip(1)) {
        for i in 0..5 { nodes.push(*a+(*b-*a)*(f64::from(i)/5.)); }
    }
    nodes.rotate_left(2);
    nodes
}
