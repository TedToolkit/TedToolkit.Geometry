// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::surface::ruled_strip as kernel;
use solidcore_ops::ruled_strip::{self as ops, Reach};
use std::cell::Cell;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, FRAC_PI_6};

const X: [f64; 3] = [1., 0., 0.];
const FOLD_LENGTH: f64 = 11.547_005_383_792_516;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
fn flag(v: bool) -> f64 { if v { 1. } else { 0. } }
fn tri(v: Option<bool>) -> f64 { v.map_or(-1., flag) }

#[derive(Clone, Copy, Debug)]
enum Failure { Folding, Geometry }

fn track(key: &str, reach: f64, mut try_cut: impl FnMut(f64) -> Result<Option<f64>, Failure>) {
    let mut attempted = Vec::<f64>::new();
    let classifications = Cell::new(0);
    let result = ops::up_to_target(reach, |length| {
        attempted.push(length);
        try_cut(length)
    }, |error| {
        classifications.set(classifications.get() + 1);
        matches!(error, Failure::Folding)
    });
    // The sequence shows which failures affect the initial and bracketed branches.
    let (code, value) = match result {
        Ok(Reach::Cut(value)) => (0., value),
        Ok(Reach::Missed) => (1., -1.),
        Ok(Reach::Folded) => (2., -1.),
        Err(Failure::Geometry) => (3., -1.),
        Err(Failure::Folding) => panic!("folding is a searchable failure"),
    };
    row(key, [code, value, attempted.len() as f64, classifications.get() as f64].into_iter().chain(attempted));
}

fn strip(length: f64, fold: f64, target: f64) -> Result<Option<f64>, Failure> {
    if length >= fold { Err(Failure::Folding) }
    else { Ok((length >= target).then_some(target)) }
}

fn tangent(f: f64, scale: f64) -> [f64; 3] {
    let (s, c) = (f * FRAC_PI_2).sin_cos();
    [-s * scale, c * scale, 0.]
}

fn main() {
    row("strip-parameters", [0., FRAC_PI_6, -FRAC_PI_3, ops::ANGLE_LIMIT].into_iter()
        .map(|angle| ops::ruling_angle(angle).unwrap()).chain([
            flag(ops::ruling_angle(FRAC_PI_2).is_none()), flag(ops::ruling_angle(f64::NAN).is_none()),
            ops::far_tolerance(10., 5.), ops::MAX_HALVINGS as f64,
            kernel::halved_length(2000.), kernel::length_between(7.8125, 15.625),
            kernel::length_between(1e308, 1.6e308),
        ]));
    let mut parameters = Vec::new();
    let no_fold = ops::strip_folds(|f| { parameters.push(f); Some((X, X)) });
    row("sample-parameters", [tri(no_fold)].into_iter().chain(parameters));
    row("strip-folds", [5., 11.5, 11.6, 15.].into_iter().map(|length| {
        let radius = 10. - length * FRAC_PI_3.sin();
        tri(ops::strip_folds(|f| Some((tangent(f, 10.), tangent(f, radius)))))
    }).chain([
        tri(ops::strip_folds(|_| None)),
        tri(ops::strip_folds(|_| Some((X, [f64::NAN, 0., 0.])))),
        tri(ops::strip_folds(|_| Some((X, [1e-9, 0., 0.])))),
        tri(ops::strip_folds(|_| Some((X, [1.01e-9, 0., 0.])))),
    ]));
    let at = |f| Some(([f, if f == 0.5 { 1e-4 } else { 0. }, 0.], [f, 0., 0.]));
    row("strip-deviation", [
        tri(ops::strays(5e-5, at)), tri(ops::strays(2e-4, at)), tri(ops::strays(1e-4, at)),
        tri(ops::strays(1., |_| None)), tri(ops::strays(1., |_| Some(([f64::NAN, 0., 0.], [0.; 3])))),
        tri(ops::strays(f64::NAN, at)), tri(ops::strays(f64::INFINITY, at)), tri(ops::strays(-1., at)),
        tri(ops::strays(0., |f| Some(([f, 0., 0.], [f, 0., 0.])))),
        tri(ops::strays(1e-5, |f| Some(([f, if f == 1. / 128. { 1. } else { 0. }, 0.], [f, 0., 0.])))),
    ]);
    row("cut-away", [[2., 1., 0.], [0., 1., 0.], [-2., 0., 0.], [1e-9, 0., 0.]]
        .into_iter().map(|step| flag(ops::cut_away(step, X, 1e-9))));
    track("direct-cut", 2000., |length| strip(length, FOLD_LENGTH, 4.));
    track("bisected-cut", 2000., |length| strip(length, FOLD_LENGTH, 10.));
    track("past-fold", 2000., |length| strip(length, FOLD_LENGTH, 14.));
    track("miss", 2000., |length| strip(length, f64::INFINITY, 5000.));
    track("always-folds", 2000., |_| Err(Failure::Folding));
    track("initial-failure", 10., |_| Err(Failure::Geometry));
    track("failure-in-bracket", 32., |length| {
        if length >= 32. { Err(Failure::Folding) }
        else if length >= 22. { Err(Failure::Geometry) }
        else { Ok((length >= 20.5).then_some(20.5)) }
    });
}
