use ssi::piece::{V3, norm, sub};
use ssi::shapes::{plane, sphere};
use ssi::{CurvePoint, Error, Intersection, Options, Patch, Stats, intersect_bodies};

use super::emit;

const X: V3 = [1., 0., 0.];
const Y: V3 = [0., 1., 0.];
const Z: V3 = [0., 0., 1.];

pub(super) fn run() {
    let a = vec![horizontal(0., [6., 7.]), horizontal(0., [0., 1.]), horizontal(0., [-1., 0.])];
    let vertical = |u| plane([0.; 3], X, Z, u, [-1., 1.]);
    let b = vec![vertical([-0.35, 0.43]), vertical([-7., -6.]), vertical([0.43, 1.]), vertical([-1., -0.35])];
    let radial = vec![
        sphere([0.;3], X, Y, 1., [180., 360.], [-90., 90.]),
        sphere([0.;3], X, Y, 1., [0., 180.], [-90., 90.]),
    ];
    let split = vec![horizontal(0.35, [0.13, 2.]), horizontal(0.35, [-2., 0.13])];
    let upper = vec![horizontal(1., [0., 2.]), horizontal(1., [-2., 0.])];
    let tiny = vec![horizontal(1. - 5e-15, [-2., 2.])];
    let full = vec![sphere([0.;3], X, Y, 1., [0., 360.], [-90., 90.])];
    let overlaps = vec![horizontal(0., [-1., 1.]), horizontal(0., [-1., 1.])];
    let left = paraboloid([-1., 0.], [1., 2.]);
    let right = paraboloid([0., 1.], [1., 2.]);
    for (name, a, b) in [
        ("patch-set-open", a.clone(), b.clone()),
        ("patch-set-open-swapped", b, a),
        ("patch-set-circle", radial.clone(), split),
        ("patch-set-touch-dedup", radial, upper),
        ("patch-set-tiny-loop", full, tiny),
        ("patch-set-arc-dedup", overlaps.clone(), vec![vertical([-1., 1.])]),
        ("patch-set-empty", overlaps, vec![]),
        ("patch-set-saddle", vec![left, right], vec![paraboloid([-1., 1.], [2., 1.])]),
    ] {
        let options = Options { tolerance: 1e-9, max_step: 0.008, ..Options::default() };
        let result = intersect_bodies(&a, &b, &options).unwrap_or_else(|e| panic!("{name}: {e}"));
        let mut values = vec![result.curves.len() as f64, result.points.len() as f64, result.vertices.len() as f64];
        for c in &result.curves {
            let n = c.points.len();
            let chord = |x: &CurvePoint, y: &CurvePoint| norm(sub(x.p, y.p));
            let length = c.points.windows(2).map(|w| chord(&w[0], &w[1])).sum::<f64>() +
                if c.closed { chord(&c.points[n-1], &c.points[0]) } else { 0. };
            let mut pairs = c.points.iter().map(|p| (p.a.patch, p.b.patch)).collect::<Vec<_>>();
            pairs.sort_unstable();
            pairs.dedup();
            values.extend([if c.closed { 1. } else { 0. }, length, pairs.len() as f64]);
            for (i,j) in pairs {
                values.extend([i as f64,j as f64]);
            }
            for k in 0..=8 {
                witness(&c.points[k * (n - 1) / 8], &a, &b, &mut values);
            }
        }
        for p in &result.points {
            witness(p, &a, &b, &mut values);
        }
        for v in result.vertices {
            values.extend(v);
        }
        emit(name, &values);
        emit_stats(&format!("{name}-stats"), &result.stats);
    }
    diagnostic_cases();
}

fn diagnostic_cases() {
    let base = generic(0., 0.);
    let crossing = generic(0., 0.8);
    let apart = generic(3., 0.8);
    let options = Options { tolerance: 1e-9, ..Options::default() };
    for (name, other) in [("patch-search-regular", crossing.clone()), ("patch-search-apart", apart)] {
        let outcome = intersect_bodies(std::slice::from_ref(&base), &[other], &options)
            .unwrap_or_else(|error| panic!("{name}: {error}"));
        emit(name, &[outcome.curves.len() as f64, outcome.points.len() as f64, outcome.vertices.len() as f64]);
        emit_stats(&format!("{name}-stats"), &outcome.stats);
    }
    let budget = Options { budget: 0, ..options };
    let coarse = Options { resolution: 2., budget: 256, ..options };
    let flat = horizontal(0., [-1., 2.]);
    let contact = flat_contact();
    emit_failure("patch-search-budget",
        intersect_bodies(std::slice::from_ref(&flat), std::slice::from_ref(&contact), &budget));
    emit_failure("patch-search-unresolved",
        intersect_bodies(&[flat], &[contact], &coarse));
}

fn flat_contact() -> Patch {
    let power = |i: usize, c: f64| (-c).powi((6-i) as i32) * (1.-c).powi(i as i32);
    let poles = (0..7).flat_map(|i| (0..7).map(move |j| [i as f64/6., j as f64/6., 64.*(power(i,0.37)+power(j,0.64))])).collect();
    let knots = [vec![0.;7], vec![1.;7]].concat();
    Patch { u_degree:6, v_degree:6, u_count:7, v_count:7, poles, weights:None,
        u_knots:knots.clone(), v_knots:knots, analytic:None }
}

fn emit_failure(name: &str, outcome: Result<Intersection, Error>) {
    let Err(error) = outcome else {
        emit(name, &[0.]);
        return;
    };
    let code = match error.code() {
        "BOOLEAN_TANGENT" => 1., "BAD_PATCH" => 2., "MARCHING_STALLED" => 3.,
        "EXIT_DIVERGED" => 4., "ARC_UNFINISHED" => 5., _ => unreachable!(),
    };
    let mut values = vec![code];
    if let Error::Tangent { at, detail } = error {
        values.push(if detail.contains("could not be separated within") { 1. } else { 0. });
        if let Some(at) = at {
            values.extend(at);
        }
    }
    emit(name, &values);
}

fn emit_stats(name: &str, stats: &Stats) {
    emit(name, &[stats.pieces_a as f64, stats.pieces_b as f64, stats.candidates as f64,
        stats.pairs as f64, stats.leaves as f64, stats.arcs as f64]);
}

fn generic(shift: f64, skew: f64) -> Patch {
    let poles = (0..4).flat_map(|i| (0..4).map(move |j| {
        let (u, v) = (i as f64 / 3., j as f64 / 3.);
        [
            shift + u + 0.025 * ((7*i+3*j+i*j)%5) as f64,
            v + 0.02 * ((3*i+5*j+2*i*j)%7) as f64,
            0.2*u*u + 0.07*v*v + 0.027*((8*i+4*j+3*i*j)%7) as f64 + skew*(u-0.46),
        ]
    })).collect();
    Patch {
        u_degree: 3, v_degree: 3, u_count: 4, v_count: 4, poles,
        weights: Some((0..4).flat_map(|i| (0..4).map(move |j| 0.65+0.077*((5*i+7*j+3*i*j)%13) as f64)).collect()),
        u_knots: vec![0.,0.,0.,0.,1.,1.,1.,1.], v_knots: vec![0.,0.,0.,0.,1.,1.,1.,1.], analytic: None,
    }
}

fn witness(p: &CurvePoint, a: &[Patch], b: &[Patch], out: &mut Vec<f64>) {
    let [u0,u1,v0,v1] = a[p.a.patch].domain().unwrap();
    let [s0,s1,t0,t1] = b[p.b.patch].domain().unwrap();
    out.extend(p.p);
    out.extend([p.a.patch as f64, p.b.patch as f64,
        (p.a.u-u0)/(u1-u0), (p.a.v-v0)/(v1-v0), (p.b.u-s0)/(s1-s0), (p.b.v-t0)/(t1-t0)]);
}

fn horizontal(z: f64, u: [f64; 2]) -> Patch {
    plane([0., 0., z], X, Y, u, [-2., 2.])
}

fn paraboloid(u: [f64; 2], weights: [f64; 2]) -> Patch {
    let x = [u[0], 0.5 * (u[0] + u[1]), u[1]];
    let xx = [u[0]*u[0], u[0]*u[1], u[1]*u[1]];
    let poles = (0..3).flat_map(|i| (0..3).map(move |j| [
        x[i], j as f64 - 1., weights[0]*xx[i] + weights[1]*[1., -1., 1.][j],
    ])).collect();
    Patch {
        u_degree: 2, v_degree: 2, u_count: 3, v_count: 3, poles, weights: None,
        u_knots: [vec![u[0];3], vec![u[1];3]].concat(), v_knots: vec![-1.,-1.,-1.,1.,1.,1.], analytic: None,
    }
}
