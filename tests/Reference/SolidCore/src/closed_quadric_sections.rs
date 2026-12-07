use ssi::piece::{norm, sub};
use ssi::shapes::{plane, sphere};
use ssi::{Options, Patch, intersect_bodies};

use super::emit;

pub(super) fn run() {
    let broad = [-2., 2.];
    let unit = [-1., 1.];
    let x = [1., 0., 0.];
    let y = [0., 1., 0.];
    let plane_at = |z| plane([0., 0., z], x, y, broad, broad);
    let globe = sphere([0.; 3], x, y, 1., [0., 360.], [-90., 90.]);
    let cap = sphere([0.; 3], x, y, 1., [15., 72.], [5., 85.]);
    let paraboloid = bowl(unit, unit, 1., 1.);
    let stripe = plane([0., 0., 0.36], x, y, [0.15, 0.3], broad);
    let cropped = bowl([-0.2, 0.8], [-0.15, 0.9], 1., 1.);
    let rotated = bowl(unit, unit, 2., 0.5);
    let tilted = plane([0.05, -0.15, 0.24], [0.8, 0.6, 0.], [-0.6, 0.8, 0.25], broad, broad);
    let level = plane_at(0.3);
    let n = [0.36, -0.48, 0.8];
    let p = n.map(|a| a * (1. - 5e-15));
    let tilted_sphere = plane(p, [0.8, 0.6, 0.], [-0.48, 0.64, 0.6], broad, broad);
    for (name, a, b) in [
        ("quadric-sphere-tiny", plane_at(1. - 5e-15), globe.clone()),
        ("quadric-sphere-tilted-tiny", tilted_sphere, globe.clone()),
        ("quadric-sphere-touch", plane_at(1.), globe.clone()),
        ("quadric-sphere-near-touch", plane_at(1. + 2e-10), globe.clone()),
        ("quadric-sphere-apart", plane_at(1.1), globe),
        ("quadric-sphere-bounded", cap, level),
        ("quadric-paraboloid-tiny", plane_at(1e-14), paraboloid.clone()),
        ("quadric-paraboloid-touch", paraboloid.clone(), plane_at(0.)),
        ("quadric-paraboloid-apart", plane_at(-0.1), paraboloid.clone()),
        ("quadric-paraboloid-stripe", stripe, paraboloid),
        ("quadric-paraboloid-window", cropped, plane_at(0.36)),
        ("quadric-tilted-ellipse", tilted, rotated),
    ] {
        let options = Options { tolerance: 1e-8, max_step: 0.01, ..Options::default() };
        let result = intersect_bodies(&[a], &[b], &options).unwrap_or_else(|error| panic!("{name}: {error}"));
        let mut values = vec![result.curves.len() as f64, result.points.len() as f64, result.vertices.len() as f64];
        for curve in &result.curves {
            let count = curve.points.len();
            let diameter = curve.points.iter().fold(0.0_f64, |max, p| max.max(
                curve.points.iter().map(|q| norm(sub(q.p, p.p))).fold(0.0, f64::max)));
            let stations = [0, (count - 1)/4, (count - 1)/2, 3*(count - 1)/4, count - 1];
            values.extend([if curve.closed { 1. } else { 0. }, diameter, stations.len() as f64]);
            for index in stations {
                let q = curve.points[index];
                values.extend(q.p);
                values.extend([q.a.u, q.a.v, q.b.u, q.b.v]);
            }
        }
        for q in result.points {
            values.extend(q.p);
            values.extend([q.a.u, q.a.v, q.b.u, q.b.v]);
        }
        emit(name, &values);
    }
}

fn bowl(u: [f64; 2], v: [f64; 2], x_scale: f64, y_scale: f64) -> Patch {
    let quadratic = |a: [f64; 2]| [a[0]*a[0], a[0]*a[1], a[1]*a[1]];
    let points = |a: [f64; 2]| [a[0], (a[0]+a[1])/2., a[1]];
    let (xs, ys) = (points(u), points(v));
    let (xx, yy) = (quadratic(u), quadratic(v));
    Patch {
        u_degree: 2, v_degree: 2, u_count: 3, v_count: 3,
        poles: (0..3).flat_map(|i| (0..3).map(move |j| [xs[i], ys[j], x_scale*xx[i]+y_scale*yy[j]])).collect(),
        weights: None, u_knots: vec![u[0], u[0], u[0], u[1], u[1], u[1]],
        v_knots: vec![v[0], v[0], v[0], v[1], v[1], v[1]],
        analytic: None,
    }
}
