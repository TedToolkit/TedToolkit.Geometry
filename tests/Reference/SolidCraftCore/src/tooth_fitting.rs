// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the pinned tooth-spline fitting, extraction and section entry points.

use std::f64::consts::{FRAC_PI_2, PI};

use solidcore::error::teeth::{TeethFailure, Why};
use solidcore::teeth::{
    Outline, Piece, Point, Role, bspline,
    fit::{Fitted, bezier_pieces, cubic_beziers, fit, fitted, one_piece, profile_pieces},
    involute::{External, Fit, hub_for}, outline::space_section, section::{cutter_section, outline_loop, space_region},
    straight::{StraightSpline, TipCorner},
};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn at(radius: f64, angle: f64) -> Point { [radius * angle.cos(), radius * angle.sin()] }

fn round_tooth(source: f64) -> Outline {
    let points = (0..=192).map(|i| at(3., -FRAC_PI_2 + PI * f64::from(i) / 192.)).collect();
    Outline::new(2, vec![Piece::Curve { points, role: Role::Flank }], source).unwrap()
}

fn describe_spline(piece: &Piece) -> Vec<f64> {
    let Piece::Spline { degree, knots, control, .. } = piece else { panic!("expected a fitted spline") };
    [*degree as f64, control.len() as f64].into_iter().chain(knots.iter().copied())
        .chain(control.iter().copied().flatten()).chain([0., 0.17, 0.5, 0.83, 1.].into_iter()
            .flat_map(|u| bspline::point(*degree, knots, control, u).unwrap())).collect()
}

fn integrated_values(result: &Fitted) -> Vec<f64> {
    let outline = &result.outline;
    let (root, top) = outline.radii();
    let loop_ = outline_loop(outline.teeth(), outline.pitch_angle(), outline.tooth(), top, 0., outline.tolerance()).unwrap();
    let space = space_section(outline, 0., top + 0.5).unwrap();
    let (after, before) = space.corners;
    let cutter = cutter_section(&space.floor, after, before, root, 5., top + 0.5, outline.tolerance()).unwrap().unwrap();
    let square = space_region(&space.floor, after, before, top + 0.5, outline.tolerance()).unwrap();
    [f64::from(outline.teeth()), outline.tooth().len() as f64, result.within.iter().flatten().count() as f64,
        result.source_tolerance, outline.tolerance(), root, top, loop_.pieces.len() as f64,
        cutter.middle, cutter.from[0], cutter.from[1], cutter.to[0], cutter.to[1], cutter.axis_dir.x, cutter.axis_dir.y,
        flag(cutter.spans == square.spans), flag(cutter.joints == square.joints)]
        .into_iter().collect()
}

fn is_reason<T>(result: solidcore::Result<T>, expected: Why) -> bool {
    result.err().is_some_and(|e| matches!(e.teeth_failure(), Some(TeethFailure::Invalid(found)) if *found == expected))
}

fn main() {
    let samples = round_tooth(0.00012);
    for degree in [2, 3, 5, 9] {
        let result = fit(&samples, 0.007, degree).unwrap();
        let piece = &result.outline.tooth()[0];
        row(&format!("symmetric-{degree}"), describe_spline(piece));
        row(&format!("bounded-{degree}"), [result.source_tolerance, result.within[0].unwrap()]);
    }
    let result = fitted(&samples, 0.007).unwrap();
    let Piece::Spline { knots, control, .. } = &result.tooth()[0] else { unreachable!() };
    let cubic = cubic_beziers(knots, control).unwrap();
    let general = bezier_pieces(3, knots, control).unwrap();
    let profile = profile_pieces(3, knots, control, 0.007).unwrap();
    row("beziers", [flag(profile == general), flag(cubic.iter().zip(&general).all(|(a, b)| a.as_slice() == b.as_slice())), cubic.len() as f64]
        .into_iter().chain(cubic.iter().copied().flatten().flatten()));

    let shaft = External { module: 1.5, teeth: 20, pressure_angle: 30., addendum: 0.5, dedendum: 0.85,
        shift: 0., tool_tip_radius: 0.4, thinning: 0. };
    let hub_fit = Fit { side_clearance: 0.06, hub_addendum: 0.5, tip_clearance: 0.2, hub_fillet_radius: 0.3, form_clearance: 0.05 };
    let involute = shaft.outline(1e-6).unwrap();
    let fitted_shaft = fit(&involute, 1e-3, 3).unwrap();
    row("involute-section", integrated_values(&fitted_shaft));
    let an_inner = hub_for(&shaft, &hub_fit).unwrap().outline(1e-6).unwrap();
    let fitted_hub = fit(&an_inner, 1e-3, 3).unwrap();
    let hull = outline_loop(fitted_hub.outline.teeth(), fitted_hub.outline.pitch_angle(), fitted_hub.outline.tooth(),
        fitted_hub.outline.radii().1, 0., 1e-3).unwrap();
    row("involute-hub", [f64::from(fitted_hub.outline.teeth()), fitted_hub.outline.tooth().len() as f64,
        fitted_hub.within.iter().flatten().count() as f64, hull.pieces.len() as f64]);

    let line = Piece::Line { from: [2., -1.], to: [2., 0.], role: Role::Flank };
    let arc = Piece::Arc { centre: [0., 0.], radius: 2., start: 0., sweep: 0.35, role: Role::Tip };
    let flat = [line.clone(), Piece::Line { from: [2., 0.], to: [2., 1.], role: Role::Root }];
    for (name, run) in [("flat-run", flat), ("arc-run", [line.clone(), arc])] {
        let (bezier, bound) = one_piece(&run, 0.015).unwrap();
        row(name, [bound].into_iter().chain(describe_spline(&bezier)));
    }

    let straight = StraightSpline { teeth: 6, major_diameter: 28., minor_diameter: 23., tooth_width: 6., root_round: 0.3,
        tip: TipCorner::Chamfer { size: 0.3 } }.outline(1e-3).unwrap();
    let exact = fit(&straight, 1e-3, 3).unwrap();
    row("unchanged", [flag(exact.outline.tooth() == straight.tooth()), exact.within.iter().flatten().count() as f64]);
    let unjoined = [line, Piece::Line { from: [2.01, 0.], to: [2., 1.], role: Role::Root }];
    row("refusals", [is_reason(fit(&samples, 0.001, 3), Why::SourceTooCoarse), fit(&samples, 0.007, 1).is_err(),
        fit(&samples, 0.007, 10).is_err(), is_reason(fit(&straight, 1e-14, 3), Why::ToleranceTooFineForSize),
        is_reason(one_piece(&[], 0.001), Why::RunEmpty), is_reason(one_piece(&unjoined, 0.015), Why::RunNotJoined)].map(flag));
}
