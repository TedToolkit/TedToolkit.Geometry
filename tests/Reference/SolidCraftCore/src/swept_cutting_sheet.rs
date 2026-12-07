// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::curve_sweep::{self as sweep, Sample, SweepRefusal};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

const O: [f64; 3] = [0., 0., 0.];
const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const Z: [f64; 3] = [0., 0., 1.];
const MIN: [f64; 3] = [-2., -4., -7.];
const MAX: [f64; 3] = [5., 6., 9.];
const CENTER: [f64; 3] = [2., -3., 4.];
const START: [f64; 3] = [4., -3., 4.];

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn direction(key: &str, samples: &[Sample], request: Option<[f64; 3]>) {
    let (status, direction) = match sweep::sweep_direction(samples, request) {
        Ok(direction) => (0., direction),
        Err(SweepRefusal::NoFace) => (1., O),
        Err(SweepRefusal::NoDirection) => (2., O),
        Err(SweepRefusal::AlongFace) => (3., O),
    };
    row(key, [status].into_iter().chain(direction));
}

fn turns(key: &str, points: &[[f64; 3]], axis: [f64; 3]) {
    let orientation = sweep::loop_turn(points, axis).map_or(0., |ccw| if ccw { 1. } else { -1. });
    row(key, [sweep::turn_about(points, axis), orientation]);
}

fn main() {
    let tilted = |degrees: f64| {
        let (sin, cos) = degrees.to_radians().sin_cos();
        [0., cos, sin]
    };
    let samples = [
        Sample { at: O, feet: vec![([0., 0., 5.], X), ([0., 0., 1.], [0., 3., 0.])] },
        Sample { at: X, feet: vec![(X, Z), (X, X)] },
    ];
    let flat = [Sample { at: O, feet: vec![(O, Z)] }];
    let opposing = [flat[0].clone(), Sample { at: X, feet: vec![(X, [0., 0., -1.])] }];
    direction("mean", &samples, None);
    direction("override", &samples, Some([0., 0., -4.]));
    direction("0.99-degrees", &flat, Some(tilted(0.99)));
    direction("1.01-degrees", &flat, Some(tilted(1.01)));
    direction("missing", &[], None);
    direction("explicit-only", &[], Some([0., 2., 0.]));
    direction("canceled", &opposing, None);
    direction("non-finite", &flat, Some([f64::NAN, 0., 1.]));

    let line = sweep::line_strip([1., 2., 3.], [1., 12., 13.], Z).expect("oblique line");
    row("line-strip", line.origin.into_iter().chain(line.u).chain(line.v).chain([line.length]));
    for (key, angle, sweep_axis) in [("positive-arc", 0.8, Z), ("negative-arc", -0.8, Z), ("opposite-axis", 0.8, [0., 0., -1.])] {
        let strip = sweep::arc_strip(START, CENTER, Z, angle, sweep_axis).expect("parallel-axis circular strip");
        row(key, strip.origin.into_iter().chain(strip.x).chain(strip.y).chain([strip.radius])
            .chain(strip.angles).chain([if strip.left_inside { 1. } else { 0. }]));
    }
    let tilted = sweep::arc_strip(START, CENTER, [0., 3., 4.], 0.8, [0., 0.6, 0.8]).expect("tilted parallel axes");
    row("tilted-parallel-arc", tilted.x.into_iter().chain(tilted.y).chain([tilted.radius]));
    for (key, angle) in [("quarter-bezier", FRAC_PI_2), ("negative-beziers", -1.6), ("full-beziers", TAU)] {
        let pieces = sweep::arc_beziers(START, CENTER, Z, angle).expect("rational arc pieces");
        row(key, pieces.into_iter().flatten().flatten());
    }

    let bezier = [[0., 0., 0., 1.], [1., 1., 0., 0.5], [3., 0., 1., 1.]];
    let dir = [0., 0.6, 0.8];
    let net = sweep::extruded_rows(&bezier, dir, MIN, MAX).expect("bounded cutting sheet");
    row("extruded-rows", net.into_iter().flatten().flatten());
    row("extension", [
        sweep::reach_past(MIN, MAX, START),
        if sweep::closes(START, [4.000000001, -3., 4.]) { 1. } else { 0. },
        if sweep::closes(START, [4.0000001, -3., 4.]) { 1. } else { 0. },
    ].into_iter().chain(sweep::run_on(START, [2., 0., 2.], -2.).expect("backward"))
      .chain(sweep::run_on_across(START, [2., 0., 2.], Z, 2.).expect("across sweep")));
    row("refusals", [
        sweep::line_strip(O, Z, Z).is_none(),
        sweep::line_strip(O, O, Z).is_none(),
        sweep::arc_strip(START, CENTER, Z, PI, [1e-14, 0., 1.]).is_none(),
        sweep::arc_beziers(CENTER, CENTER, Z, PI).is_none(),
        sweep::arc_beziers(START, CENTER, Z, TAU + 1e-8).is_none(),
        sweep::extruded_rows(&[[0., 0., 0., 1.], [0., 0., 1., 1.]], Z, MIN, MAX).is_none(),
        sweep::extruded_rows(&[[0., 0., 0., 1.], [3., 0., 1., 0.]], Z, MIN, MAX).is_none(),
        sweep::run_on_across(O, [1e-11, 0., 1.], Z, 3.).is_none(),
    ].map(|refused| if refused { 1. } else { 0. }));

    let square = [O, X, [1., 1., 2.], Y, O];
    turns("turn-square", &square, Z);
    turns("turn-reversed", &square, [0., 0., -1.]);
    turns("turn-repeated", &[O, X, X, [1., 1., 2.], Y, O], Z);
    turns("turn-crossing", &[O, [4., 4., 0.], [0., 4., 0.], [6., 0., 0.], O], Z);
    turns("turn-touch", &[O, [2.4, 2.4, 0.], [4., 4., 0.], [0., 4., 0.], [6., 0., 0.], O], Z);
    turns("turn-no-area", &[O, X, [2., 0., 0.], O], Z);
}
