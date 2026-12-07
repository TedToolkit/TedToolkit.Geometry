// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::affine::{self, Fit, Matrix};
use solidcore_ops::form_cage::fit_displacements;
use solidcore_record::Vec3;

const ZERO: Vec3 = Vec3::new(0., 0., 0.);
const X: Vec3 = Vec3::new(1., 0., 0.);
const Y: Vec3 = Vec3::new(0., 1., 0.);
const Z: Vec3 = Vec3::new(0., 0., 1.);
const AXES: [Vec3; 3] = [X, Y, Z];

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn xyz(value: Vec3) -> [f64; 3] { [value.x, value.y, value.z] }

fn map_values(map: &Matrix) -> impl Iterator<Item = f64> + '_ {
    xyz(affine::point(map, ZERO)).into_iter().chain(AXES.into_iter().flat_map(|axis| xyz(affine::vector(map, axis))))
}

fn fit(key: &str, source: &[Vec3], target: &[Vec3]) {
    let (kind, map) = match affine::fit_between(source, target).expect("reference point fit") {
        Fit::Rigid(map) => (1., map),
        Fit::Affine(map) => (2., map),
    };
    row(key, [kind].into_iter().chain(map_values(&map)));
}

fn registration() {
    fit("translation", &[Vec3::new(2., 3., 4.)], &[Vec3::new(-1., 5., 7.)]);
    let source = [ZERO, X, Y, Z, Vec3::new(2., 3., 4.)];
    let turn = affine::rotation([4., -3., 1.], [1., 0., 1.], 0.7).unwrap();
    fit("rigid", &source, &source.map(|p| affine::point(&turn, p)));
    let stretch = affine::from_frame(X, [Vec3::new(2., 0.125, 0.), Vec3::new(0., 3., 0.), Vec3::new(0., 0., 4.)]);
    let target = source.map(|p| affine::point(&stretch, p));
    fit("affine", &source, &target);
    let planar = [ZERO, X, Y, Vec3::new(1., 1., 0.)];
    fit("planar", &planar, &planar.map(|p| Vec3::new(2. * p.x, 3., -8. * p.y)));

    let mut inconsistent = target;
    inconsistent[4].x += 0.01;
    let almost_x = Vec3::new(100000003., 100000004., 100000006.) / 4096.;
    let almost_y = Vec3::new(100000000., 100000001., 100000002.) / 4096.;
    let refuses = |a: &[Vec3], b: &[Vec3]| affine::fit_between(a, b).is_none();
    row("fit-refusals", [
        refuses(&source, &inconsistent),
        refuses(&source, &source.map(|p| Vec3::new(-p.x, p.y, p.z))),
        refuses(&planar, &planar.map(|p| Vec3::new(p.x, 0., 0.))),
        refuses(&[ZERO, X, Y, Z], &[ZERO, almost_x, almost_y, almost_x + almost_y]),
        refuses(&[ZERO, X], &[ZERO, Y]),
        refuses(&[ZERO], &[Vec3::new(f64::NAN, 0., 0.)]),
        refuses(&[ZERO], &[ZERO, X]),
        refuses(&[], &[]),
    ].map(f64::from));

    row("frames", [
        affine::proper_axes(AXES, 0.),
        affine::proper_axes([X, Z, Y], 1e-9),
        affine::proper_axes(AXES, 1.),
        affine::mapped_axes(&stretch, [X, X, Z]).is_some(),
    ].map(f64::from));
    row("mapped-axes", affine::mapped_axes(&stretch, AXES).unwrap().into_iter().flat_map(xyz));
    let origin = Vec3::new(4., -3., 1.);
    let offset = Vec3::new(-2., 3., 4.);
    row("rigid-motion", map_values(&affine::rigid_motion(offset, origin, Vec3::new(2., -1., 4.), 0.8).unwrap()));
    row("near-zero-motion", map_values(&affine::rigid_motion(offset, origin, ZERO, 1e-13).unwrap()));
    row("motion-refusal", [f64::from(affine::rigid_motion(offset, origin, ZERO, 0.8).is_err())]);
}

fn solve(key: &str, rows: &[&[f64]], rhs: &[f64], damping: f64) {
    let coefficients: Vec<_> = rows.iter().map(|row| row.to_vec()).collect();
    row(key, fit_displacements(&coefficients, rhs, rows[0].len(), damping).expect("reference damped fit"));
}

fn damped() {
    solve("column-space", &[&[1., 1.], &[1., 0.], &[0., 1.]], &[2., 1., 1.], 1.);
    solve("row-space", &[&[1., 1., 0.], &[1., 0., 1.]], &[3., 3.], 1.);
    solve("duplicate-columns", &[&[1., 1.]], &[6.], 1.);
    solve("overdetermined", &[&[1.], &[1.]], &[2., 4.], 1.);
    solve("rank-deficient", &[&[1., 2., -1.], &[2., 4., -2.], &[0., 0., 0.]], &[0.5, -1.5, 2.], 0.03125);
    solve("tiny-pivot-above-floor", &[&[0.]], &[1.], f64::from_bits(1e-18f64.to_bits() + 1));
    let rejects = |coefficients: &[Vec<f64>], rhs: &[f64], columns, damping| {
        fit_displacements(coefficients, rhs, columns, damping).is_err()
    };
    row("fit-system-refusals", [
        rejects(&[vec![1.]], &[f64::NAN], 1, 1.),
        rejects(&[vec![1.]], &[1.], 2, 1.),
        rejects(&[vec![1.]], &[1.], 1, 0.),
        rejects(&[vec![0.]], &[1.], 1, 1e-18),
        rejects(&[vec![1e200]], &[1.], 1, 1.),
        rejects(&[], &[], 1, 1.),
        rejects(&[vec![1.]], &[1.], 769, 1.),
    ].map(f64::from));
}

fn main() {
    registration();
    damped();
}
