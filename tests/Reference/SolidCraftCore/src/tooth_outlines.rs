// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the pinned outline, sampling, crossing, and space-section entry points.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, TAU};

use solidcore::error::teeth::{TeethFailure, Why};
use solidcore::math::det;
use solidcore::teeth::{Outline, Piece, Point, Role, involute::Internal, outline::{self, SpaceSection}};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn line(from: Point, to: Point) -> Piece { Piece::Line { from, to, role: Role::Flank } }

fn circle(radius: f64, angle: f64) -> Point { [radius * det::cos(angle), radius * det::sin(angle)] }

fn arc(centre: Point, radius: f64, start: f64, sweep: f64, role: Role) -> Piece {
    Piece::Arc { centre, radius, start, sweep, role }
}

fn spline(degree: usize, knots: &[f64], control: &[Point], role: Role) -> Piece {
    Piece::Spline { degree, knots: knots.to_vec(), control: control.to_vec(), role }
}

fn polygon(points: &[Point]) -> Vec<Piece> {
    (0..points.len()).map(|i| line(points[i], points[(i + 1) % points.len()])).collect()
}

fn piece(piece: &Piece) -> Vec<f64> {
    let mut out = vec![piece.role() as u8 as f64];
    out.extend(piece.start().unwrap());
    out.extend(piece.end().unwrap());
    match piece {
        Piece::Arc { centre, radius, start, sweep, .. } => out.extend([0., centre[0], centre[1], *radius, *start, *sweep]),
        Piece::Line { .. } => out.push(1.),
        Piece::Curve { points, .. } => out.extend([2., points.len() as f64]),
        Piece::Spline { degree, .. } => out.extend([3., *degree as f64]),
    }
    out
}

fn describe(key: &str, outline: &Outline) {
    let points = outline.points();
    let per_tooth = points.len() / outline.teeth() as usize;
    let area = points.iter().zip(points.iter().cycle().skip(1)).map(|(a, b)| a[0] * b[1] - b[0] * a[1]).sum::<f64>() / 2.;
    let (low, high) = outline.radii();
    row(key, [outline.teeth() as f64, per_tooth as f64, points.len() as f64, outline.pitch_angle(), low, high, area].into_iter()
        .chain([points[0], points[per_tooth / 2], points[per_tooth - 1], points[per_tooth % points.len()], points[points.len() - 1]].into_iter().flatten())
        .chain(outline.tooth().iter().flat_map(piece)));
}

fn describe_space(key: &str, space: &SpaceSection) {
    row(key, [space.pieces.len() as f64, space.floor.len() as f64, space.middle, space.from, space.to,
        if space.apart { 1. } else { 0. }].into_iter().chain(space.corners.0).chain(space.corners.1)
        .chain(space.pieces.iter().flat_map(piece)).chain(space.floor.iter().flat_map(piece)));
}

fn refusal(result: solidcore::Result<Outline>) -> f64 {
    let error = match result { Ok(_) => return 0., Err(error) => error };
    match error.teeth_failure().unwrap() {
        TeethFailure::OutOfRange { .. } => 20.,
        TeethFailure::NotProved { .. } => 3.,
        TeethFailure::Invalid(why) => match why {
            Why::OutlineNotFinite => 1., Why::PiecesDoNotJoin => 2., Why::CurveTooFine => 4., Why::OutlineTooFine => 5.,
            Why::TooCoarse => 6., Why::NotCounterClockwise => 7., Why::CrossesItself => 8., Why::CrossingCheckTooIntricate => 9.,
            _ => panic!("{error}"),
        },
        _ => panic!("{error}"),
    }
}

fn main() {
    let square = Outline::new(4, vec![line([1., -1.], [1., 1.])], 1.0e-3).unwrap();
    describe("square", &square);
    row("turned-square", outline::points_of(4, square.tooth(), 1.0e-3, 0.2).unwrap().into_iter().flatten());
    let rounded = Outline::new(4, vec![line([1., -0.6], [1., 0.6]), arc([0.6, 0.6], 0.4, 0., FRAC_PI_2, Role::Fillet)], 1.0e-5).unwrap();
    describe("rounded-square", &rounded);

    let (si, co) = det::sin_cos(FRAC_PI_4);
    let k = 0.2652;
    let curve = spline(3, &[0., 0., 0., 0., 0.5, 0.5, 1., 1., 1., 1.],
        &[[1., 0.], [1., k], [co + k * si, si - k * co], [co - k * si, si + k * co], [k, 1.], [0., 1.]], Role::Flank);
    describe("spline", &Outline::new(4, vec![curve], 1.0e-4).unwrap());
    let touching = [[0., 0.], [1., 0.], [1., 1.], [2., 1.], [2., 2.], [1., 2.], [1., 1.], [0., 1.]];
    describe("touching", &Outline::new(1, polygon(&touching), 1.0e-3).unwrap());
    let teeth = 2000;
    let pitch = TAU / f64::from(teeth);
    let turn = arc([10., 0.], 10. * det::sin(pitch / 2.), -(FRAC_PI_2 + pitch / 2.), TAU / 2. + pitch, Role::Tip);
    describe("large-touching-ring", &Outline::new(teeth, vec![turn], 1.0e-4).unwrap());
    let clockwise = [[1., 0.], [0., -1.], [-1., 0.], [0., 1.]];
    let cross = [[2., 2.], [-1., -1.], [-1., 1.], [2., -2.]];
    let cross_at_vertex = [[0., 0.], [2., 0.], [2., 2.], [1., 1.], [0., 2.], [0., 1.], [1., 1.], [1., 3.], [-1., 3.], [-1., 0.]];
    let cross_at_edge = [[0., 0.], [4., 0.], [4., 2.], [2., 0.], [2., -1.], [5., -1.], [5., 3.], [0., 3.]];
    row("outline-refusals", [refusal(Outline::new(1, polygon(&clockwise), 1.0e-3)), refusal(Outline::new(1, polygon(&cross), 1.0e-3)),
        refusal(Outline::new(1, polygon(&cross_at_vertex), 1.0e-3)), refusal(Outline::new(1, polygon(&cross_at_edge), 1.0e-3)),
        refusal(Outline::new(4, vec![line([1., -1.], [1., 0.9])], 1.0e-3)),
        refusal(Outline::new(4, vec![line([1., f64::NAN], [1., 1.])], 1.0e-3)),
        refusal(Outline::new(0, square.tooth().to_vec(), 1.0e-3)),
        refusal(Outline::new(4, Vec::new(), 1.0e-3))]);

    let curve_with_gap = |gap| {
        let to = TAU / 64. - gap / 0.1;
        Piece::Curve { points: (0..=256).map(|i| circle(0.1, to * f64::from(i) / 256.)).collect(), role: Role::Tip }
    };
    let tolerance = 4.0e-9;
    row("curve-closing-gap", [refusal(Outline::new(64, vec![curve_with_gap(tolerance / 128.)], tolerance)),
        refusal(Outline::new(64, vec![curve_with_gap(tolerance / 8.)], tolerance)),
        if outline::points_of(64, &[curve_with_gap(tolerance / 8.)], tolerance, 0.).is_err() { 1. } else { 0. }]);

    let hub = Internal { module: 1.5, teeth: 20, pressure_angle: 30., space_width: 2.35, minor_radius: 14., major_radius: 15.9, fillet_radius: 0.15 };
    describe("rounded-hub", &hub.outline(1.0e-3).unwrap());
    describe("sharp-hub", &Internal { fillet_radius: 0., ..hub }.outline(1.0e-3).unwrap());
    describe("cusp-hub", &Internal { minor_radius: hub.base_radius().unwrap(), ..hub }.outline(1.0e-3).unwrap());

    let top = vec![
        arc([0., 0.], 2., -0.2, 0.2, Role::Tip), arc([0., 0.], 2., 0., 0.2, Role::Tip),
        spline(1, &[0., 0., 1., 1.], &[circle(2., 0.2), circle(1., 0.4)], Role::Flank),
        arc([0., 0.], 1., 0.4, FRAC_PI_2 - 0.8, Role::Root),
        line(circle(1., FRAC_PI_2 - 0.4), circle(2., FRAC_PI_2 - 0.2)),
    ];
    let tops = Outline::new(4, top, 1.0e-3).unwrap();
    describe_space("flat-tops", &outline::space_section(&tops, -0.1, 3.).unwrap());
    describe_space("wrapped-tops", &outline::space_section_of(4, tops.tooth(), 2., -FRAC_PI_2 - 0.1, 3.).unwrap());
    let point = Outline::new(4, vec![line([2., 0.], circle(1., FRAC_PI_4)), line(circle(1., FRAC_PI_4), [0., 2.])], 1.0e-3).unwrap();
    describe_space("pointed-tops", &outline::space_section(&point, 0.1, 3.).unwrap());
    let circle_only = Outline::new(4, vec![arc([0., 0.], 2., 0., FRAC_PI_2, Role::Tip)], 1.0e-3).unwrap();
    row("space-refusals", [outline::space_section(&tops, f64::NAN, 3.).is_err(), outline::space_section(&tops, 0., 2.).is_err(),
        outline::space_section(&circle_only, 0., 3.).is_err()].map(|value| if value { 1. } else { 0. }));
}
