// Compile the same private fitter as the pinned SSI dispatcher.
use ssi::field::Bern;
use ssi::piece::{norm, sub, Piece, V3};
use ssi::Patch;

use super::{emit, sum};
include!(concat!(env!("OUT_DIR"), "/ssi_algebraic.rs"));

const PROBE: V3 = [0.34, 0.29, 0.43];

pub(super) fn run() {
    let mut plane = patch(1, 1, 2, |u, v| {
        let (x, y) = (u as f64, v as f64);
        [x, y, 0.2 + 0.3*x - 0.1*y]
    });
    plane.weights = Some(vec![1., 0.75, 1.4, 2.]);
    let ring = [[1., 0.], [1., 1.], [0., 1.], [-1., 1.], [-1., 0.]];
    let middle = 0.5_f64.sqrt();
    let mut cylinder = patch(2, 1, 5, |u, v| [ring[u][0], ring[u][1], v as f64]);
    cylinder.weights = Some([1., middle, 1., middle, 1.].into_iter().flat_map(|w| [w, w]).collect());
    let sphere = revolution(0., 1.);
    let torus = revolution(2., 0.5);
    let paraboloid = patch(2, 2, 3, |u, v| [u as f64/2., v as f64/2., last(u, 2) + last(v, 2)]);
    let cubic = patch(3, 2, 4, |u, v| [u as f64/3., v as f64/2., last(u, 3) + last(v, 2)]);
    let crease = patch(2, 1, 5, |u, v| {
        let x = u as f64/4.;
        [x, v as f64, (x - 0.5).abs()]
    });
    let constant = patch(1, 1, 2, |_, _| [4., -3., 2.]);
    for (name, patch) in [
        ("algebraic-plane", plane), ("algebraic-cylinder", cylinder), ("algebraic-sphere", sphere),
        ("algebraic-torus", torus), ("algebraic-paraboloid", paraboloid), ("algebraic-cubic", cubic),
        ("algebraic-crease", crease), ("algebraic-constant", constant),
    ] {
        let Some(form) = Algebraic::of(&patch, 0) else {
            emit(name, &[0.]);
            continue;
        };
        let pieces = patch.bezier_pieces(0).expect("fit uses valid pieces");
        let (value, gradient, magnitude) = form.value(PROBE);
        let probe_foot = form.foot(PROBE);
        let mut observation = vec![form.degree as f64, form.residual, pieces.len() as f64];
        observation.extend([value, magnitude]);
        observation.extend(gradient);
        observation.extend(probe_foot);
        for piece in &pieces {
            let (composed, scale) = form.compose(piece);
            observation.extend([composed.du as f64, composed.dv as f64, composed.max_abs() / scale]);
        }
        emit(name, &observation);
    }
}

fn last(index: usize, degree: usize) -> f64 {
    if index == degree { 1. } else { 0. }
}

fn revolution(major: f64, minor: f64) -> Patch {
    let ring = [[1., 0.], [1., 1.], [0., 1.]];
    let weights = [1., 0.5_f64.sqrt(), 1.];
    let mut result = patch(2, 2, 3, |u, v| {
        let radius = major + minor * ring[v][0];
        [radius * ring[u][0], radius * ring[u][1], minor * ring[v][1]]
    });
    result.weights = Some(weights.into_iter().flat_map(|u| weights.map(|v| u*v)).collect());
    result
}

fn patch(du: usize, dv: usize, nu: usize, at: impl Fn(usize, usize) -> V3) -> Patch {
    let nv = dv + 1;
    let mut poles = Vec::new();
    for u in 0..nu {
        for v in 0..nv {
            poles.push(at(u, v));
        }
    }
    let knots = |degree, count| {
        let mut output = vec![0.; degree + 1];
        if count > degree + 1 {
            output.extend(vec![0.5; count - degree - 1]);
        }
        output.extend(vec![1.; degree + 1]);
        output
    };
    Patch {
        u_degree: du, v_degree: dv, u_count: nu, v_count: nv,
        poles, weights: None, u_knots: knots(du, nu), v_knots: knots(dv, nv), analytic: None,
    }
}
