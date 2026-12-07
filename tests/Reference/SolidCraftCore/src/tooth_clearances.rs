// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the pinned signed clearance queries and rotational sweep entry points.

use std::f64::consts::{FRAC_PI_4, TAU};

use solidcore::error::teeth::{TeethFailure, Why};
use solidcore::teeth::{Outline, Piece, Point, Role,
    involute::{External, Fit, spline_pair}, mesh::{Body, Gap, Material, gap}, pair::{Gaps, Motion, Pair, Part}};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn corners(x0: f64, y0: f64, x1: f64, y1: f64) -> [Point; 4] {
    [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

fn bar(x0: f64, y0: f64, x1: f64, y1: f64, side: Material) -> Body {
    Body::new(corners(x0, y0, x1, y1).to_vec(), side).unwrap()
}

fn outline(points: &[Point]) -> Outline {
    let pieces = points.iter().copied().zip(points.iter().copied().cycle().skip(1)).map(|(from, to)|
        Piece::Line { from, to, role: Role::Flank }).collect();
    Outline::new(1, pieces, 1.0e-3).unwrap()
}

fn gap_values(found: Option<Gap>) -> [f64; 4] {
    found.map_or([0.; 4], |g| [1., g.distance, g.at[0], g.at[1]])
}

fn sweep_values(found: Gaps) -> [f64; 5] {
    [flag(found.least.is_some()), found.least.map_or(0., |g| g.distance), flag(found.most.is_some()), found.most.unwrap_or(0.), found.least_at]
}

fn main() {
    let inside = Material::Inside;
    let outside = Material::Outside;
    let a = bar(0., 0., 1., 1., inside);
    let hole = bar(-0.1, -0.1, 1.1, 1.1, outside);
    let repeated = Body::new(vec![[0., 0.], [1., 0.], [1., 0.], [1., 1.], [0., 1.]], inside).unwrap();
    row("body-placements", a.placed(0.4, [2., -3.]).points().iter().copied().flatten());
    row("square-gaps", [
        gap(&a, &a.placed(0., [1.25, 0.]), 0.5).unwrap(), gap(&a, &a.placed(0., [1.3, 1.4]), 1.).unwrap(),
        gap(&a, &a.placed(0., [0.9, 0.2]), 0.5).unwrap(), gap(&a, &a.placed(0., [3., 0.]), 0.5).unwrap(),
        gap(&a, &hole, 0.5).unwrap(), gap(&a.placed(0., [0.15, 0.]), &hole, 0.5).unwrap(),
        gap(&repeated, &a.placed(0., [1.3, 1.4]), 1.).unwrap(),
        gap(&a, &hole, 1.0e5).unwrap(),
    ].into_iter().flat_map(gap_values));

    let horizontal = bar(-50., -1., 50., 1., inside);
    let vertical = bar(-1., -50., 1., 50., inside);
    let thin = bar(-0.002, -50., 0.002, 50., inside);
    let square = bar(-1., -1., 1., 1., inside).placed(FRAC_PI_4, [0., 0.]);
    let clipped_corner = 2_f64.sqrt() - 0.003;
    let clip = bar(-80., clipped_corner, 80., clipped_corner + 5., inside);
    row("crossing-gaps", [
        gap(&horizontal, &vertical, 0.3).unwrap(), gap(&vertical, &horizontal, 1.).unwrap(), gap(&horizontal, &vertical, 5.).unwrap(),
        gap(&horizontal, &vertical.placed(0.077 * 17., [3., 0.2]), 0.5).unwrap(), gap(&horizontal, &thin, 0.5).unwrap(),
        gap(&horizontal, &thin, 2.).unwrap(), gap(&square, &clip, 1.).unwrap(), gap(&horizontal, &vertical, 1.0e-7).unwrap(),
    ].into_iter().flat_map(gap_values));

    let left = bar(-10., -1., 0., 1., inside);
    let beside = bar(0., -40., 3., 40., inside);
    let corner = bar(0., 1., 10., 3., inside);
    let point_on_side = bar(-1., -1., 1., 1., inside).placed(FRAC_PI_4, [2_f64.sqrt(), 0.]);
    row("touching-gaps", [
        gap(&left, &beside, 0.25).unwrap(), gap(&left, &corner, 0.25).unwrap(), gap(&point_on_side, &left, 3.).unwrap(),
        gap(&left, &beside.placed(0., [0.0001, 0.]), 0.25).unwrap(), gap(&left, &beside.placed(0., [-0.0001, 0.]), 0.25).unwrap(),
    ].into_iter().flat_map(gap_values));

    let peg = bar(-1., -1., 1., 1., inside);
    let bore = bar(-1.1, -1.1, 1.1, 1.1, outside);
    row("outside-material", [gap(&peg, &bore, 0.5).unwrap(), gap(&peg.placed(0., [2.5, 0.]), &bore, 0.5).unwrap(),
        gap(&bar(1.5, -60., 1.8, 60., inside), &bore, 0.5).unwrap(), gap(&bar(30., -1., 32., 1., inside), &bore, 0.5).unwrap()]
        .into_iter().flat_map(gap_values));

    let clockwise = vec![[0., 0.], [0., 1.], [1., 1.], [1., 0.]];
    let crosses = vec![[2., 2.], [-1., -1.], [-1., 1.], [2., -2.]];
    row("body-refusals", [Body::new(clockwise, inside).is_err(), Body::new(crosses, inside).is_err(),
        Body::new(vec![[1., 0.], [1., 1.]], inside).is_err(),
        Body::new(vec![[1., 0.], [f64::NAN, 1.], [0., 1.]], inside).is_err(),
        gap(&a, &a, f64::NAN).is_err(), gap(&a, &a, 1.0e-300).is_err(),
        gap(&a, &a.placed(f64::NAN, [0., 0.]), 0.5).is_err(),
        gap(&a.placed(0., [f64::INFINITY, 0.]), &a, 0.5).is_err()].map(flag));

    let pair = Pair {
        first: Part { outline: outline(&corners(-1., -1., 1., 1.)), material: inside, axis: [0., 0.] },
        second: Part { outline: outline(&corners(-0.5, -0.2, 0.5, 0.2)), material: inside, axis: [2., 0.] },
        motion: Motion::Turning { ratio: -0.35 }, second_start: 0.37, cycle: -0.8,
    };
    let (part_a, part_b) = pair.bodies().unwrap();
    row("unplaced-pair", part_a.points().iter().chain(part_b.points()).copied().flatten());
    row("reverse-pair", [0., -0.2, -0.7].into_iter().flat_map(|turn| {
        let (angle, axis) = pair.second_at(turn);
        [angle, axis[0], axis[1]].into_iter().chain(gap_values(pair.gap_at(turn, 1.5).unwrap()))
    }));
    let apart = Pair { second: Part { axis: [500., 0.], ..pair.second.clone() }, ..pair.clone() };
    row("pair-sweeps", [pair.through(-0.2, 0.8, 5, 1.5).unwrap(), pair.through(0., 0.8, 5, 0.36).unwrap(),
        pair.through_a_cycle(5, 1.5).unwrap(), pair.through(0.15, 0.8, 1, 1.5).unwrap(),
        Pair { cycle: 0., ..pair.clone() }.through_a_cycle(7, 1.5).unwrap(),
        Pair { cycle: f64::NAN, ..pair.clone() }.through_a_cycle(7, 1.5).unwrap(), apart.through_a_cycle(3, 0.5).unwrap()]
        .into_iter().flat_map(sweep_values));

    let shaft = External { module: 1.5, teeth: 20, pressure_angle: 30., addendum: 0.5, dedendum: 0.85,
        shift: 0., tool_tip_radius: 0.4, thinning: 0. };
    let fit = Fit { side_clearance: 0.06, hub_addendum: 0.5, tip_clearance: 0.2, hub_fillet_radius: 0.3, form_clearance: 0.05 };
    let spline = spline_pair(&shaft, &fit, 1.0e-3).unwrap();
    let half_play = fit.side_clearance / (2. * shaft.pitch_radius().unwrap());
    row("spline-clearances", [0., 0.5 * half_play, 1.5 * half_play, TAU / f64::from(shaft.teeth)]
        .into_iter().flat_map(|phase| sweep_values(Pair { second_start: phase, ..spline.clone() }.through_a_cycle(5, 0.5).unwrap())));
    let too_much = spline.through(0., 1., 100_000, 0.5).unwrap_err();
    row("pair-refusals", [pair.through(0., 1., 0, 0.5).is_err(), pair.through(0., 1., 100_001, 0.5).is_err(),
        pair.through(0., f64::NAN, 3, 0.5).is_err(), pair.gap_at(f64::INFINITY, 0.5).is_err(),
        pair.gap_at(0., -1.).is_err(), Pair { second_start: f64::NAN, ..pair.clone() }.gap_at(0., 0.5).is_err(),
        Pair { first: Part { axis: [1.0e6, 0.], ..pair.first.clone() }, ..pair.clone() }.gap_at(0., 0.5).is_err(),
        matches!(too_much.teeth_failure(), Some(TeethFailure::Invalid(Why::TooMuchTurning)))].map(flag));
}
