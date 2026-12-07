// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::eval::{Curve2, SurfaceEval};
use solidcore::eval::planar_tensor::{PlanarTensor, rectangular_trim};
use solidcore_ops::face_surface;
use solidcore_record::brep::{Curve, Edge, Face, Loop, OrientedEdge, Surface};

const UNIT: [[f64; 2]; 2] = [[0., 1.]; 2];
const SQUARE: [[f64; 2]; 2] = [[-1., 1.]; 2];
const KNOTS: [f64; 4] = [-2., -2., 3., 3.];

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn spline(z: f64) -> Surface {
    Surface::Spline {
        u_knots: vec![0., 0., 1., 1.],
        v_knots: vec![0., 0., 1., 1.],
        points: vec![vec![[2., 3., 4.], [2., 5., 4.]], vec![[4., 3., 4.], [4., 5., z]]],
    }
}

fn chart(surface: &Surface) -> Option<PlanarTensor> {
    PlanarTensor::of(&SurfaceEval::new(&solidcore_convert::surface(surface).unwrap()).unwrap(), UNIT)
}

fn record() -> (Face, Vec<Edge>) {
    let corners = [[2., 3., 4.], [4., 3., 4.], [4., 5., 4.], [2., 5., 4.]];
    let edge = |i| {
        let [start, end] = if i == 2 { [3, 2] } else { [i, (i + 1) % 4] };
        let [a, b] = [corners[start], corners[end]];
        Edge {
            curve: if i == 0 {
                let [x, y, z] = a;
                let [u, v, w] = b;
                Curve::RationalSpline { knots: KNOTS.to_vec(), homogeneous: vec![[x, y, z, 1.], [2. * u, 2. * v, 2. * w, 2.]] }
            } else {
                Curve::Spline { knots: KNOTS.to_vec(), points: vec![a, b] }
            },
            nurbs: None, interval: [-2., 3.], vertices: [start as u32, end as u32], tolerance: 0., uses: vec![],
        }
    };
    let edges: Vec<_> = (0..4).map(edge).collect();
    let uses = (0..4).map(|i| OrientedEdge {
        edge: i, forward: i != 2,
        pcurve: solidcore_convert::record_curve2(Curve2::Spline { knots: KNOTS.to_vec(), points: vec![[0., 0.], [1., 1.]] }),
    }).collect();
    (Face { surface: spline(4.), nurbs: None, domain: UNIT, loops: vec![Loop::Edges { edges: uses }] }, edges)
}

fn observations() {
    let plane = chart(&spline(4.)).unwrap();
    row("frame", [plane.origin, plane.u, plane.v].into_iter().flat_map(|p| p.to_array()));
    let (face, edges) = record();
    let rational = plane.parameter_curve(solidcore_convert::curve(&edges[0].curve).unwrap()).unwrap();
    let Curve2::RationalSpline { ref knots, ref homogeneous } = rational else { panic!("weight loss") };
    row("projection", knots.iter().chain(homogeneous.iter().flatten()).copied());
    row("values", [-2., 0., 3.].into_iter().flat_map(|t| rational.eval(t).unwrap()));
    let mut face = face.clone();
    assert!(face_surface::planar_tensor(&mut face, &edges).unwrap());
    let Surface::Plane { origin, u_axis, v_axis } = face.surface else { panic!("expected analytical plane") };
    row("adopted", origin.into_iter().chain(u_axis).chain(v_axis).chain(face.domain.into_iter().flatten()));
    let Loop::Edges { edges: trims } = &face.loops[0] else { panic!("expected edge loop") };
    row("loop-order", trims.iter().flat_map(|trim| [trim.edge as f64, f64::from(trim.forward)]));
    let mut boundary = Vec::new();
    for trim in trims {
        let pcurve = solidcore_convert::curve2(&trim.pcurve);
        boundary.extend([-2., 0., 3.].into_iter().flat_map(|t| pcurve.eval(t).unwrap()));
    }
    row("trim-values", boundary);
    row("rectangle", [f64::from(face_surface::rectangular_trim(&face, SQUARE))]);

    let mut opposite = face.clone();
    opposite.surface = Surface::Plane { origin, u_axis: v_axis, v_axis: u_axis };
    row("orientation", [face_surface::opposed(&face, &face).unwrap(), face_surface::opposed(&face, &opposite).unwrap()].map(f64::from));
}

fn refusals() {
    let (face, edges) = record();
    let mut lifted = Face { surface: spline(4.001), ..face.clone() };
    let mut vertex = face.clone();
    vertex.loops.push(Loop::Vertex { vertex: 0 });
    let original = vertex.clone();
    let result = face_surface::planar_tensor(&mut vertex, &edges);
    let mut line = edges.clone();
    line[0].curve = Curve::Line { start: [2., 3., 4.], end: [4., 3., 4.] };
    let mut bare_line = face.clone();
    let line_result = face_surface::planar_tensor(&mut bare_line, &line);
    let mut bad_edge = face.clone();
    let Loop::Edges { edges: uses } = &mut bad_edge.loops[0] else { unreachable!() };
    uses[0].edge = 9;
    let before = bad_edge.clone();
    let invalid = face_surface::planar_tensor(&mut bad_edge, &edges);
    row("face-refusals", [
        !face_surface::planar_tensor(&mut lifted, &edges).unwrap(),
        result.is_err() && vertex == original,
        line_result.is_err() && bare_line == face,
        invalid.is_err() && bad_edge == before,
    ].map(f64::from));

    let overflow = Curve2::RationalSpline { knots: KNOTS.to_vec(), homogeneous: vec![[0., 0., 1.], [f64::MAX, 0., f64::MIN_POSITIVE]] };
    let negative = Curve2::RationalSpline { knots: KNOTS.to_vec(), homogeneous: vec![[0., 0., 1.], [-1., -1., -1.]] };
    let invalid = Curve2::Spline { knots: KNOTS.to_vec(), points: vec![[0., 0.], [1., f64::NAN]] };
    let diagonal = Curve2::Spline { knots: KNOTS.to_vec(), points: vec![[0., 0.], [1., 2.]] };
    let diagonal_box = PlanarTensor::parameter_box([&diagonal].into_iter()).unwrap();
    row("hull-bounds", diagonal_box.into_iter().flatten());
    row("hull-refusals", [
        PlanarTensor::parameter_box([&overflow].into_iter()).is_none(),
        PlanarTensor::parameter_box([&negative].into_iter()).is_none(),
        PlanarTensor::parameter_box([&invalid].into_iter()).is_none(),
        PlanarTensor::parameter_box(std::iter::empty()).is_none(),
    ].map(f64::from));

    let mut planar = face.clone();
    face_surface::planar_tensor(&mut planar, &edges).unwrap();
    let Loop::Edges { edges: uses } = &planar.loops[0] else { unreachable!() };
    let curves: Vec<_> = uses.iter().map(|trim| solidcore_convert::curve2(&trim.pcurve)).collect();
    let inward = |height| Curve2::Spline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        points: vec![[-1., -1.], [0., -1. + height], [1., -1.]],
    };
    let mut near = curves.clone();
    near[0] = inward(1e-6);
    let mut curved = curves.clone();
    curved[0] = inward(1e-4);
    let mut hole = planar.clone();
    hole.loops.push(hole.loops[0].clone());
    row("trim-refusals", [
        rectangular_trim(&near, SQUARE),
        !rectangular_trim(&curved, SQUARE),
        !rectangular_trim(&curves[..3], SQUARE),
        !face_surface::rectangular_trim(&hole, SQUARE),
    ].map(f64::from));
}

fn partial_edge() {
    let (mut face, mut edges) = record();
    edges[0].curve = Curve::Spline {
        knots: vec![-3., -3., 4., 4.],
        points: vec![[1.6, 3., 4.], [4.4, 3., 4.]],
    };
    face_surface::planar_tensor(&mut face, &edges).unwrap();
    let Loop::Edges { edges: uses } = &face.loops[0] else { unreachable!() };
    let projected = solidcore_convert::curve2(&uses[0].pcurve);
    let Curve2::Spline { ref knots, .. } = projected else { unreachable!() };
    row("partial-edge", edges[0].interval.into_iter().chain(face.domain.into_iter().flatten())
        .chain(knots.iter().copied())
        .chain(edges[0].interval.into_iter().flat_map(|t| projected.eval(t).unwrap())));
}

fn main() {
    observations();
    refusals();
    partial_edge();
}
