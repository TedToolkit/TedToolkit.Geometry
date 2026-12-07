// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cases in solidcore/tests/loft_centerline.rs and solidcore-ops/tests/centerline.rs.

use std::f64::consts::{FRAC_PI_2, PI};
use solidcore::{Kernel, Vec3};
use solidcore::curve::curve::Curve;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::sweep::{
    loft_rails::{RailSection, centerline::{SectionPlane, centerline_crossings, loft_centerline, straightened}},
    stations::{Path, Piece},
};
use solidcore_ops::{body::Body, sweep::{
    Curve as InputCurve, centerline as ops, controlled::Piece as InputPiece, railed::RailSection as InputSection,
}};

const R: f64 = 10.;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn v(x: f64, y: f64, z: f64) -> Vec3 { Vec3::new(x, y, z) }
fn arr(a: Vec3) -> [f64; 3] { [a.x, a.y, a.z] }
fn flag(b: bool) -> f64 { if b { 1. } else { 0. } }
fn line(a: Vec3, b: Vec3) -> Piece { Piece::Line { a, b } }
fn vertical(z0: f64, z1: f64) -> Piece { line(v(0., 0., z0), v(0., 0., z1)) }
fn arc(angle: f64) -> Piece { Piece::Arc { centre: Vec3::ZERO, axis: Vec3::Z, start: v(R, 0., 0.), angle } }
fn path(pieces: Vec<Piece>) -> Path { Path { pieces } }
fn zplane(z: f64) -> (Vec3, Vec3) { (v(0., 0., z), Vec3::Z) }

fn crossings() {
    let k = Kernel::default();
    let straight = path(vec![vertical(0., 10.)]);
    let split = path(vec![vertical(0., 5.), vertical(5., 10.)]);
    let half = path(vec![arc(PI)]);
    let most = path(vec![arc(1.5 * PI)]);
    let multi = path(vec![arc(2.5 * PI)]);
    for (key, given, point, normal) in [
        ("line-interior", &straight, v(0., 0., 4.), Vec3::Z),
        ("line-start", &straight, Vec3::ZERO, Vec3::Z),
        ("line-end", &straight, v(0., 0., 10.), Vec3::Z),
        ("line-clear", &straight, v(0., 0., 12.), Vec3::Z),
        ("shared-end", &split, v(0., 0., 5.), Vec3::Z),
        ("arc-one", &half, v(5., 0., 0.), Vec3::X),
        ("arc-two", &half, v(0., 5., 0.), Vec3::Y),
        ("arc-tangent", &half, v(0., 10., 0.), Vec3::Y),
        ("arc-opposite-tangent", &most, v(-10., 0., 0.), Vec3::X),
        ("arc-multiple-turns", &multi, v(0., 5., 0.), Vec3::Y),
        ("arc-parallel-clear", &half, v(0., 0., 2.), Vec3::Z),
    ] {
        row(key, given.plane_crossings(point, normal).unwrap());
    }
    let helix = path(vec![Piece::Helix { centre: Vec3::ZERO, axis: Vec3::Z, start: v(R, 0., 0.), angle: 1., rise: 1. }]);
    row("plane-refusals", [
        flag(straight.plane_crossings(Vec3::ZERO, Vec3::X).is_err()),
        flag(half.plane_crossings(Vec3::ZERO, Vec3::Z).is_err()),
        flag(half.plane_crossings(Vec3::ZERO, Vec3::ZERO).is_err()),
        flag(helix.plane_crossings(Vec3::ZERO, Vec3::Z).is_err()),
    ]);

    let about = |x| (v(x, 0., 1.), Vec3::Y);
    row("nearest-crossings", centerline_crossings(&k, &half, &[about(8.), about(-7.)]).unwrap());
    row("descending-crossings", centerline_crossings(&k, &straight, &[zplane(10.), zplane(4.), zplane(0.)]).unwrap());
    let corner = path(vec![vertical(0., 5.), line(v(0., 0., 5.), v(5., 0., 5.))]);
    row("section-refusals", [
        flag(centerline_crossings(&k, &half, &[about(8.), about(0.)]).is_err()),
        flag(centerline_crossings(&k, &corner, &[zplane(0.), zplane(4.)]).is_err()),
        flag(centerline_crossings(&k, &straight, &[zplane(0.), zplane(12.)]).is_err()),
        flag(centerline_crossings(&k, &straight, &[zplane(0.), zplane(8.), zplane(4.)]).is_err()),
        flag(centerline_crossings(&k, &straight, &[zplane(4.), zplane(4.)]).is_err()),
    ]);

    let quarter = path(vec![arc(FRAC_PI_2)]);
    let planes = [
        SectionPlane { origin: v(R, 0., 0.), x: Vec3::X, y: Vec3::Z, middle: v(R, 0., 0.) },
        SectionPlane { origin: v(0., R + 1., 0.), x: Vec3::Y, y: Vec3::Z, middle: v(0., R, 0.) },
    ];
    let moved = straightened(&k, &quarter, &planes).unwrap();
    row("straightened", moved.into_iter().flat_map(|p| arr(p.origin).into_iter().chain(arr(p.x)).chain(arr(p.y)).chain(arr(p.middle))));
    let input_planes: Vec<_> = planes.iter().map(|p| solidcore_record::Plane {
        origin: arr(p.origin).into(), x: arr(p.x).into(), y: arr(p.y).into(),
    }).collect();
    let middles: Vec<_> = planes.iter().map(|p| arr(p.middle)).collect();
    let result = ops::straightened_planes(&input_arc(FRAC_PI_2), &input_planes, &middles).unwrap();
    row("straightened-ops", result.into_iter().flat_map(|p| {
        [p.origin.x,p.origin.y,p.origin.z,p.x.x,p.x.y,p.x.z,p.y.x,p.y.y,p.y.z]
    }));
    let bad = [SectionPlane { x: Vec3::Z, ..planes[0] }];
    row("straightening-refusals", [flag(straightened(&k, &quarter, &bad).is_err())]);

    let lead = path(vec![line(v(R, -5., 0.), v(R, 0., 0.)), arc(FRAC_PI_2)]);
    let lead_planes = [SectionPlane { origin: v(R, -5., 0.), middle: v(R, -5., 0.), ..planes[0] }, planes[1]];
    let lead_crossings = centerline_crossings(&k, &lead, &[(lead_planes[0].middle, Vec3::Y),
        (planes[0].middle, Vec3::Y), (planes[1].middle, Vec3::X)]).unwrap();
    row("mixed-path", lead_crossings.into_iter().chain(straightened(&k, &lead, &lead_planes).unwrap().into_iter()
        .flat_map(|p| arr(p.origin).into_iter().chain(arr(p.x)).chain(arr(p.y)).chain(arr(p.middle)))));
}

fn quarter_corners(h: f64, angle: f64) -> [Vec3; 4] {
    let (s, c) = angle.sin_cos();
    [v(R+h, 0., -h), v(R+h, 0., h), v(R-h, 0., h), v(R-h, 0., -h)]
        .map(|p| v(c * p.x, s * p.x, p.z))
}

fn flat_corners(h: f64, z: f64) -> [Vec3; 4] {
    [v(h, -h, z), v(h, h, z), v(-h, h, z), v(-h, -h, z)]
}

fn wire(corners: &[Vec3; 4], count: usize) -> Vec<Curve> {
    (0..count).map(|i| BSplineCurve::create_canonical(&CanonicalData {
        dim: 3, degree: 1, control_points: &[corners[i], corners[(i + 1) % 4]],
        form: BSplineCurveForm::Unspecified, knot_multiplicities: &[2, 2], knots: &[0., 1.],
        knot_type: KnotType::Unspecified, weights: None, trim: None,
    }).unwrap().into()).collect()
}

fn loft(key: &str, path: &Path, authored: &[([Vec3; 4], Vec3, Vec3)], cap: bool, count: usize) {
    let all: Vec<_> = authored.iter().map(|a| wire(&a.0, count)).collect();
    let sections: Vec<_> = authored.iter().zip(&all).map(|(s, curves)| RailSection {
        origin: s.1, normal: s.2, curves: curves.iter().collect(),
    }).collect();
    let mut k = Kernel::default();
    let result = loft_centerline(&mut k, &sections, path, cap).unwrap();
    let body = Body::from_kernel(result.skin.brep);
    let volume = if cap { body.volume(1e-9).unwrap() } else { 0. };
    row(key, [result.wires as f64, volume].into_iter().chain(body.counts().unwrap().map(|n| n as f64))
        .chain(result.crossings));
}

fn input_arc(angle: f64) -> [InputPiece; 1] {
    [InputPiece::Arc { centre: [0.;3], axis: [0.,0.,1.], start: [R,0.,0.], angle }]
}

fn loft_rational_strip() {
    let lower = [v(0., 0., 0.), v(1., 0., 0.), v(2., 0., 0.)];
    let upper = [v(0., 0., 10.), v(1., 0., 10.), v(2., 0., 10.)];
    let weights = [1., 0.7, 1.];
    fn quadratic(points: &[Vec3;3], weights: Option<&[f64]>) -> Curve {
        BSplineCurve::create_canonical(&CanonicalData {
            dim: 3, degree: 2, control_points: points, form: BSplineCurveForm::Unspecified,
            knot_multiplicities: &[3, 3], knots: &[0., 1.], knot_type: KnotType::Unspecified, weights, trim: None,
        }).unwrap().into()
    }
    let a = quadratic(&lower, None);
    let b = quadratic(&upper, Some(&weights));
    let sections = [
        RailSection { origin: lower[0], normal: Vec3::Z, curves: vec![&a] },
        RailSection { origin: upper[0], normal: Vec3::Z, curves: vec![&b] },
    ];
    let sweep = path(vec![vertical(0., 10.)]);
    let mut k = Kernel::default();
    let result = loft_centerline(&mut k, &sections, &sweep, false).unwrap();
    let body = Body::from_kernel(result.skin.brep);
    row("rational-strip", [result.wires as f64].into_iter().chain(body.counts().unwrap().map(|n| n as f64))
        .chain(result.crossings));
}

fn lofts() {
    let quarter = path(vec![arc(FRAC_PI_2)]);
    let a = (quarter_corners(1., 0.), v(R, 0., 0.), Vec3::Y);
    let b = (quarter_corners(2., FRAC_PI_2), v(0., R, 0.), -Vec3::X);
    loft("bend-loft", &quarter, &[a, b], true, 4);
    loft("reverse-loft", &quarter, &[b, a], true, 4);
    loft("open-loft", &quarter, &[a, b], false, 1);
    let straight = path(vec![line(v(7., 3., -5.), v(7., 3., 20.))]);
    let lo = (flat_corners(1., 0.), Vec3::ZERO, Vec3::Z);
    let mid = (flat_corners(3., 5.), v(0., 0., 5.), Vec3::Z);
    let hi = (flat_corners(2., 10.), v(0., 0., 10.), Vec3::Z);
    loft("straight-loft", &straight, &[lo, hi], true, 4);
    loft("three-section-loft", &straight, &[lo, mid, hi], true, 4);

    let input = |section: ([Vec3; 4], Vec3, Vec3)| InputSection {
        origin: arr(section.1), normal: arr(section.2),
        curves: (0..4).map(|i| InputCurve::Line {
            start: arr(section.0[i]), end: arr(section.0[(i + 1) % 4]),
        }).collect(),
    };
    let sections = [input(a), input(b)];
    let body = ops::loft_centerline(&sections, &input_arc(FRAC_PI_2), true).unwrap();
    row("bend-loft-ops", [body.volume(1e-9).unwrap()].into_iter().chain(body.counts().unwrap().map(|n| n as f64)));
    let mut bad = [input(a), input(b)];
    bad[1].curves.remove(0);
    row("loft-refusals", [
        flag(ops::loft_centerline(&sections[..1], &input_arc(FRAC_PI_2), true).is_err()),
        flag(ops::loft_centerline(&bad, &input_arc(FRAC_PI_2), true).is_err()),
        flag(ops::loft_centerline(&sections, &input_arc(1.), true).is_err()),
        flag(ops::loft_centerline(&sections, &[], true).is_err()),
    ]);
}

fn main() {
    crossings();
    lofts();
    loft_rational_strip();
}
