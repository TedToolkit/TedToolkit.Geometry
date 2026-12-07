use solidcore::{Vec3, nurbs::{crv_basic::Curve, crv_deviation::{certified_hausdorff, interpolation_bound},
    knots::periodic_uniform, math::{CPoint, NOW}}};
use solidcore_ops::curve_fit::fit_spline_bounds;

pub(super) fn run() {
    hausdorff();
    interpolation();
    fit_bounds();
}

fn hausdorff() {
    let returning = spline(1, &[[-2., 0., 0.], [-1., 0., 0.], [0.; 3], [6., 0., 0.], [0.1, 0., 0.]],
        &[0., 0., 0.25, 0.5, 0.75, 1., 1.]);
    let a = spline(1, &[[0.; 3], [1., 0., 0.]], &[0., 0., 1., 1.]);
    let b = spline(1, &[[-0.25, 2., 0.], [0.75, 2., 0.]], &[-0.25, -0.25, 0.75, 0.75]);
    let cubic = a.elevate_degree(2).unwrap();
    let short = 1. - 4. * f64::EPSILON;
    let rounded = spline(1, &[[0.; 3], [1., 0., 0.]], &[0., 0., short, short]);
    for (name, a, ia, b, ib) in [
        ("hausdorff-return", &returning, [0., 1.], &returning, [0., 0.5]),
        ("hausdorff-return-reverse", &returning, [0., 0.5], &returning, [0., 1.]),
        ("hausdorff-both", &a, [0.2, 0.85], &b, [-0.1, 0.6]),
        ("hausdorff-contained", &a, [0.2, 0.8], &cubic, [0.25, 0.75]),
        ("hausdorff-same", &a, [0., 1.], &cubic, [0., 1.]),
        ("hausdorff-short", &a, [0., 1.], &rounded, [0., short]),
        ("hausdorff-left", &returning, [0., 1.], &returning, [0.5, 1.]),
    ] {
        super::row(name, [certified_hausdorff(a, ia, b, ib).unwrap()]);
    }
    super::row("hausdorff-invalid", [
        certified_hausdorff(&a, [0., 0.5], &a, [0.5, 1.]).is_err(),
        certified_hausdorff(&a, [0.6, 0.4], &a, [0., 1.]).is_err(),
        certified_hausdorff(&a, [0., 1.5], &a, [0., 1.]).is_err(),
        certified_hausdorff(&a, [0., f64::NAN], &a, [0., 1.]).is_err(),
    ].map(status));
}

fn interpolation() {
    let line = spline(1, &[[0.; 3], [1., 0., 0.]], &[0., 0., 1., 1.]);
    let tiny = spline(1, &[[0.; 3], [1e-309, 0., 0.]], &[0., 0., 1., 1.]);
    let periodic = spline(3, &[[0.; 3], [10., 0., 0.], [10., 10., 0.], [0., 10., 0.], [0.; 3], [10., 0., 0.], [10., 10., 0.]],
        &periodic_uniform(4, 3).unwrap());
    let start = Vec3::new(50. / 6., 10. / 6., 0.);
    for (name, curve, params, points) in [
        ("interp-on", &line, &[0.25, 1.][..], &[Vec3::new(0.25, 0., 0.), Vec3::new(1., 0., 0.)][..]),
        ("interp-off", &line, &[0.25, 1.], &[Vec3::new(0.25, 0.5, 0.), Vec3::new(1., 0., 0.)]),
        ("interp-empty", &line, &[], &[]),
        ("interp-periodic", &periodic, &[0., 1.], &[start, start]),
        ("interp-subnormal", &tiny, &[0.], &[Vec3::new(0., 1e-309, 0.)]),
    ] {
        super::row(name, [interpolation_bound(curve, params, points).unwrap()]);
    }
    let mut rational = line.clone();
    rational.non_rat_to_rat();
    super::row("interp-invalid", [
        interpolation_bound(&line, &[], &[Vec3::ZERO]).is_err(),
        interpolation_bound(&line, &[f64::NAN], &[Vec3::ZERO]).is_err(),
        interpolation_bound(&line, &[0.], &[Vec3::new(f64::INFINITY, 0., 0.)]).is_err(),
        interpolation_bound(&rational, &[0.], &[Vec3::ZERO]).is_err(),
    ].map(status));
}

fn fit_bounds() {
    let first = [[0.; 3], [1., 2., 0.], [2., 2., 0.], [3., 0., 0.]];
    let second = [[3., 0., 0.], [4., 0., -3.], [5., 0., -1.], [6., 0., 0.]];
    let straight = [[0.; 3], [1., 0., 0.], [2., 0., 0.], [3., 0., 0.]];
    for (name, pieces, observations) in [
        ("fit-single", &[first][..], &[][..]),
        ("fit-joined", &[first, second], &[(0, [0., 0., 0.25]), (1, [3., 0.5, 0.]), (2, [6., 0., 0.])]),
        ("fit-straight", &[straight], &[]),
    ] {
        let bound = fit_spline_bounds(pieces, observations).unwrap();
        super::row(name, [bound.deviation, bound.bulge]);
    }
    let bad = [[0.; 3], [0., 1e9 + 1., 0.], [0.; 3], [0.; 3]];
    super::row("fit-invalid", [
        fit_spline_bounds(&[], &[]).is_err(),
        fit_spline_bounds(&[first, first], &[]).is_err(),
        fit_spline_bounds(&[first], &[(2, [0.; 3])]).is_err(),
        fit_spline_bounds(&[bad], &[]).is_err(),
    ].map(status));
}

fn spline(degree: usize, points: &[[f64; 3]], knots: &[f64]) -> Curve {
    Curve::new(points.iter().map(|&[x, y, z]| CPoint::new(x, y, z, NOW)).collect(), degree, knots.to_vec()).unwrap()
}

fn status(failed: bool) -> f64 {
    if failed { 1. } else { 0. }
}
