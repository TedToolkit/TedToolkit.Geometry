use ssi::piece::{V3, norm, sub};
use ssi::shapes::cylinder;
use ssi::{Options, Patch, intersect_bodies};

use super::emit;

pub(super) fn run() {
    let square = [-1., 1.];
    let a = graph([1., 1.], 0., 2, square, square);
    let b = graph([0.5, 0.5], 0.18, 2, square, square);
    let cropped = graph([0.5, 0.5], 0.18, 2, [0.18, 0.31], [-0.85, 0.85]);
    let tangent = graph([0.5, 0.5], 0., 2, square, square);
    let separated = graph([0.5, 0.5], -0.0001, 2, square, square);
    let saddle_a = graph([1., 2.], 0., 2, square, square);
    let saddle_b = graph([2., 1.], 0., 2, square, square);
    let high = graph([1., 1.], 0., 3, [0., 1.], [0., 1.]);
    let high_inner = graph([1., 1.], 0., 3, [0.16, 0.79], [0.21, 0.83]);
    let mut rational = cylinder([0.; 3], [1., 0., 0.], [0., 1., 0.], 1., [0., 90.], [0., 1.]);
    rational.analytic = None;
    let on_rim = graph([0.38, 0.38], 0.1, 2, [-2., 2.], [-2., 2.]);
    for (name, a, b) in [
        ("algebraic-pair-loop", a.clone(), b),
        ("algebraic-pair-clipped", cropped, a.clone()),
        ("algebraic-pair-touch", a.clone(), tangent),
        ("algebraic-pair-apart", a, separated),
        ("algebraic-pair-saddle", saddle_a, saddle_b),
        ("algebraic-pair-identical-cubic", high.clone(), high.clone()),
        ("algebraic-pair-coincident-cubic", high, high_inner),
        ("algebraic-pair-rational", rational, on_rim),
    ] {
        let options = Options { tolerance: 1e-8, max_step: 0.025, ..Options::default() };
        let result = intersect_bodies(&[a], &[b], &options).unwrap_or_else(|error| panic!("{name}: {error}"));
        let mut values = vec![result.curves.len() as f64, result.points.len() as f64, result.vertices.len() as f64];
        for curve in &result.curves {
            let count = curve.points.len();
            let length: f64 = curve.points.windows(2).map(|w| norm(sub(w[1].p, w[0].p))).sum::<f64>() +
                if curve.closed { norm(sub(curve.points[0].p, curve.points[count-1].p)) } else { 0. };
            values.extend([if curve.closed { 1. } else { 0. }, length]);
            for index in [0, (count-1)/4, (count-1)/2, 3*(count-1)/4, count-1] {
                let q = curve.points[index];
                values.extend(q.p);
                values.extend([q.a.u, q.a.v, q.b.u, q.b.v]);
            }
        }
        for q in result.points {
            values.extend(q.p);
            values.extend([q.a.u, q.a.v, q.b.u, q.b.v]);
        }
        for vertex in result.vertices {
            values.extend(vertex);
        }
        emit(name, &values);
    }
}

fn graph(coefficient: [f64; 2], height: f64, degree: usize, u: [f64; 2], v: [f64; 2]) -> Patch {
    let power = |a: [f64; 2], i: usize, d: usize| a[0].powi((d-i) as i32) * a[1].powi(i as i32);
    let linear = |a: [f64; 2], i: usize, d: usize| a[0]+(a[1]-a[0])*i as f64/d as f64;
    let poles: Vec<V3> = (0..=degree).flat_map(|i| (0..=degree).map(move |j| [
        linear(u, i, degree), linear(v, j, degree),
        height + coefficient[0]*power(u, i, degree) + coefficient[1]*power(v, j, degree),
    ])).collect();
    let knots = |a: [f64; 2]| [vec![a[0]; degree+1], vec![a[1]; degree+1]].concat();
    Patch {
        u_degree: degree, v_degree: degree, u_count: degree+1, v_count: degree+1,
        poles, weights: None, u_knots: knots(u), v_knots: knots(v), analytic: None,
    }
}
