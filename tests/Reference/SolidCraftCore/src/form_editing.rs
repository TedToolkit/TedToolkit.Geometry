// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use std::collections::BTreeSet;
use std::f64::consts::{FRAC_PI_2, TAU};

use solidcore_ops::{form_guide_curves as guides, form_transform as transforms};
use solidcore_record::{Vec3, brep::{Curve, Frame, Surface}};

const ZERO: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;
const WEIGHT: f64 = 0.375;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn xyz(v: Vec3) -> [f64; 3] { [v.x, v.y, v.z] }
fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn transform_cases() {
    let axes = [Y, -X, Z];
    let pivot = Vec3::new(4., 5., 6.);
    let point = Vec3::new(5.5, 4., 8.);
    let delta = Vec3::new(2., -3., 4.);
    let factors = [3., -0.5, 1.75];
    let scaled = transforms::scale(point, pivot, axes, factors, WEIGHT);
    let rotated = transforms::rotate(point, pivot, Z * 3., FRAC_PI_2, WEIGHT).unwrap();
    let moved = transforms::numeric(point, pivot, axes, [0.75, -2., 0.5], [0.2, -0.3, 1.1],
        factors, WEIGHT).unwrap();
    let full = transforms::numeric(point, pivot, axes, [0.75, -2., 0.5], [0.2, -0.3, 1.1],
        factors, 1.).unwrap();
    let unchanged = transforms::numeric(point, pivot, axes, [0.75, -2., 0.5], [0.2, -0.3, 1.1],
        factors, 0.).unwrap();
    row("weighted-transforms", xyz(transforms::translate(point, delta, WEIGHT)).into_iter()
        .chain(xyz(scaled)).chain(xyz(rotated)).chain(xyz(moved)).chain(xyz(full)).chain(xyz(unchanged)));

    let (length, coordinates) = transforms::translation_measure(delta, axes);
    row("measure-and-scale", [length].into_iter().chain(coordinates)
        .chain(transforms::scale_factors(delta, 2., axes))
        .chain(transforms::uniform_factors(delta, 2., X, Z))
        .chain(transforms::scale_factors(delta, 0., [X, Y, Z]).into_iter().filter(|x| x.is_finite()))
        .chain(transforms::scale_factors(Z, 0., [X, Y, Z]).into_iter().filter(|x| x.is_finite())));

    let normal = Vec3::new(0.6, 0.8, 0.);
    let [u, v] = transforms::view_plane_basis(normal, X).unwrap();
    let plane = transforms::SnapFrame::plane([u, v]).unwrap();
    let along = transforms::SnapFrame::axis(Z * 2.).unwrap();
    let plane_snap = plane.quantise(u * 1.4 + v * 0.6 + normal * 12., 1.).unwrap();
    let snap_up = along.quantise(X * 4. + Z * 0.5, 1.).unwrap();
    let snap_down = along.quantise(Z * -0.5, 1.).unwrap();
    let boundary = along.quantise(Z * 4_503_599_627_370_496., 1.).unwrap();
    row("snap-frame", xyz(u).into_iter().chain(xyz(v)).chain(xyz(plane_snap)).chain(xyz(snap_up))
        .chain(xyz(snap_down)).chain(xyz(boundary)));
    row("transform-refusals", [
        flag(transforms::rotate(point, pivot, ZERO, 1., 0.).is_none()),
        flag(transforms::rotate(point, pivot, X, f64::NAN, 1.).is_none()),
        flag(transforms::numeric(point, pivot, axes, [f64::INFINITY, 1., 1.], [0.; 3], [1.; 3], 1.).is_none()),
        flag(transforms::view_plane_basis(X, X).is_none()),
        flag(transforms::SnapFrame::axis(Vec3::new(1e-9, 0., 0.)).is_none()),
        flag(transforms::SnapFrame::plane([X, X + Y]).is_none()),
        flag(along.quantise(Z * 4_503_599_627_370_497., 1.).is_none()),
        flag(plane.quantise(X, f64::NAN).is_none()),
        flag(along.quantise(X, 0.).is_none()),
    ]);
}

fn weight_cases() {
    let points = [ZERO, X, X + Y, Y, ZERO, X * 2. + Y, X * 2., Vec3::new(1.00001, 0., 0.)];
    let faces = vec![vec![0, 1, 2, 3], vec![1, 6, 5, 2], vec![0, 4], vec![]];
    let editable = BTreeSet::from([0, 2, 3, 4, 5, 6, 7]);
    let seeds = BTreeSet::from([0, 1, 3]);
    let locked = BTreeSet::from([3, 6]);
    for (kind, key) in ["smooth", "linear", "quadratic"].into_iter().enumerate() {
        let weights = transforms::weights(&points, &faces, &seeds, &editable, &locked, 3.25, kind).unwrap();
        row(key, weights.into_iter().flat_map(|(i, w)| [i as f64, w]));
    }
    let weights = transforms::weights(&points, &faces, &BTreeSet::from([0, 7]), &editable, &locked, 2., 1).unwrap();
    row("radius-and-island", weights.into_iter().flat_map(|(i, w)| [i as f64, w]));
    let empty = BTreeSet::new();
    let err = |result: Result<_, transforms::WeightError>| match result {
        Err(transforms::WeightError::InvalidRadius) => 1.,
        Err(transforms::WeightError::InvalidSource) => 2.,
        Err(transforms::WeightError::Limit) => 3.,
        Ok(_) => 0.,
    };
    row("weight-refusals", [
        err(transforms::weights(&points, &faces, &seeds, &editable, &locked, f64::NAN, 0)),
        err(transforms::weights(&points, &faces, &seeds, &editable, &locked, 1., 3)),
        err(transforms::weights(&points, &faces, &seeds, &editable, &BTreeSet::from([8]), 1., 0)),
        err(transforms::weights(&points, &[vec![0, 8]], &empty, &empty, &empty, 1., 0)),
        err(transforms::weights(&[ZERO, Vec3::new(1e200, 0., 0.)], &[vec![0, 1]], &empty, &empty, &empty, 1., 0)),
        err(transforms::weights(&vec![ZERO; transforms::MAX_WEIGHT_POINTS + 1], &[], &empty, &empty, &empty, f64::NAN, 0)),
        err(transforms::weights(&points, &[vec![0; 262_145]], &empty, &empty, &empty, 1., 0)),
    ]);
}

fn guides_row(key: &str, curve: &Curve, range: [f64; 2], budget: usize) {
    let mut work = budget;
    let result = guides::source_curve(curve, range, &mut work);
    match result {
        Ok(pieces) => row(key, [1., work as f64, pieces.len() as f64].into_iter().chain(
            pieces.into_iter().flat_map(|piece| [piece.len() as f64].into_iter().chain(piece.into_iter().flatten())))),
        Err(_) => row(key, [0., work as f64]),
    }
}

fn guide_cases() {
    let frame = Frame { origin: [1., 2., 3.], x_axis: [0., 1., 0.], y_axis: [0., 0., 1.] };
    let line = Curve::Line { start: [1., 2., 3.], end: [2., 2., 5.] };
    let circle = Curve::Circle { frame: frame.clone(), radius: 3. };
    let ellipse = Curve::Ellipse { frame, radii: [3., 1.5] };
    let polyline = Curve::Polyline { points: vec![[0., 0., 0.], [1., 0., 0.], [1., 2., 0.], [1., 2., 3.]] };
    let cubic_knots = vec![0., 0., 0., 0., 0.3, 0.7, 1., 1., 1., 1.];
    let homogeneous = vec![[0., 0., 0., 1.], [0.5, 1., 0., 0.5], [5., 2., 0.5, 2.],
        [3., -0.25, 0.5, 1.5], [6., 2., 2., 2.], [4., 1., 2., 1.]];
    let cubic = Curve::RationalSpline { knots: cubic_knots, homogeneous: homogeneous.clone() };
    let broken_knots = vec![0., 0., 0., 0.5, 0.5, 0.5, 1., 1., 1.];
    let broken = Curve::RationalSpline { knots: broken_knots.clone(), homogeneous: homogeneous.clone() };
    guides_row("line-guide", &line, [-1., 2.], 4096);
    guides_row("circle-guide", &circle, [0.2, 1.7], 4096);
    guides_row("ellipse-guide", &ellipse, [0.2, 0.2 + TAU], 4096);
    guides_row("polyline-guide", &polyline, [0.25, 2.75], 4096);
    guides_row("rational-guide", &cubic, [0.15, 0.9], 4096);
    guides_row("broken-guide", &broken, [0., 1.], 4096);
    guides_row("circle-budget", &circle, [0.2, 1.7], 32);
    guides_row("rational-budget", &cubic, [0.15, 0.9], 69);
    guides_row("outside-domain", &polyline, [-0.25, 2.75], 4096);
    let tiny = Curve::RationalSpline { knots: vec![0., 0., 1., 1.],
        homogeneous: vec![[0., 0., 0., f64::MIN_POSITIVE], [1., 0., 0., 1.]] };
    guides_row("tiny-weight", &tiny, [0., 1.], 4096);
    let surface = Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] };
    let intersection = Curve::SurfaceIntersection { surfaces: [Box::new(surface.clone()), Box::new(surface)],
        leader: Box::new(line), tolerance: 1e-6 };
    guides_row("procedural-guide", &intersection, [0., 1.], 4096);
    let mut work = 4096;
    let spans = guides::bezier_pieces(2, &broken_knots, &homogeneous, &mut work).unwrap();
    row("split-guide-intervals", [work as f64, spans.len() as f64].into_iter()
        .chain(spans.into_iter().flat_map(|span| span.parameter)));
    let mut limited = 17;
    let refused = guides::bezier_pieces(2, &broken_knots, &homogeneous, &mut limited).is_err();
    row("split-guide-budget", [flag(refused), limited as f64]);
}

fn main() {
    transform_cases();
    weight_cases();
    guide_cases();
}
