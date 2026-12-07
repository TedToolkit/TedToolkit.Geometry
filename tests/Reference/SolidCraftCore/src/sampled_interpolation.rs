// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::geom::{polyline, spline_interpolation};
use solidcore::Vec3;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn v(x: f64, y: f64) -> Vec3 {
    Vec3::new(x, y, 0.0)
}

fn simplify(key: &str, points: &[Vec3], tolerance: f64, minimum_step: f64) {
    let result = polyline::simplify(points, tolerance, minimum_step);
    let mut remaining = points.iter().enumerate();
    row(key, result.into_iter().map(|point| {
        let bits = point.to_array().map(f64::to_bits);
        remaining.find(|(_, p)| bits == p.to_array().map(f64::to_bits))
            .expect("retained point in traversal order").0 as f64
    }));
}

fn main() {
    let corner = [v(0., 0.), v(1., 0.), v(2., 0.), v(2., 1.)];
    simplify("corner", &corner, 0.1, 0.);
    simplify("short", &corner[..2], 5., 10.);
    simplify("no-tolerance", &corner, f64::NAN, 0.);
    simplify("closed", &[v(0., 0.), v(1., 0.), v(0., 1.), v(0., 0.)], 10., 2.);
    simplify("indeterminate", &[v(0., 0.), v(f64::NAN, 0.), v(2., 0.)], 1., 0.);
    simplify("merge", &[v(0., 0.), v(1e-10, 0.), v(1., 0.)], 0., 1e-9);
    simplify("step", &[v(0., 0.), v(10., 0.), v(10., 0.09), v(20., 0.09)], 0.001, 0.1);
    simplify("original-span", &[v(0., 0.7), v(1., -0.4), v(2., -0.4), v(3., -0.2), v(4., 0.9)], 0.4, 1.05);

    let sites = [-0.25, 0.0, 0.2, 0.7, 2.0];
    let curve_samples = sites.map(|t| [t * t, t, t * (t - 0.5) * (t + 2.)]);
    for degree in [1, 2, 3, 4] {
        let result = spline_interpolation::curve(&sites, &curve_samples, degree).expect("valid curve data");
        row(&format!("curve-{degree}-knots"), result.knots);
        row(&format!("curve-{degree}-controls"), result.controls.into_iter().flatten());
    }
    let samples: Vec<_> = sites.into_iter().flat_map(|u| {
        sites.into_iter().map(move |v| Vec3::new(u + 2. * v * v, u * u * u + v, u * v * v - u * u * v))
    }).collect();
    let result = spline_interpolation::cubic_tensor(&samples, &sites).expect("valid tensor data");
    row("tensor-knots", result.knots);
    row("tensor-controls", result.controls.into_iter().flatten());
    row("sample-refusals", [
        spline_interpolation::curve(&[0., 1., 1., 2., 3.], &curve_samples, 3).is_err(),
        spline_interpolation::curve(&sites, &curve_samples[..4], 3).is_err(),
        spline_interpolation::curve(&sites, &[[f64::NAN; 3]; 5], 3).is_err(),
        spline_interpolation::cubic_tensor(&samples[..24], &sites).is_err(),
    ].map(|value| if value { 1. } else { 0. }));
}
