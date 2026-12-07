// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::rational_rim::{Curve, SplineError, rational_rim_gap, rational_rim_to_native_gap};

type Piece<'a> = ([f64; 2], Curve<'a>);
const UNIT: [f64; 2] = [0., 1.];
const LINE: [f64; 4] = [0., 0., 1., 1.];
const QUADRATIC: [f64; 6] = [0., 0., 0., 1., 1., 1.];

fn curve<'a>(degree: usize, knots: &'a [f64], ctrl: &'a [[f64; 4]]) -> Curve<'a> {
    Curve { degree, knots, ctrl }
}

fn emit(key: &str, result: Result<Option<f64>, SplineError>, remaining: usize) {
    let (code, bound) = match result {
        Ok(Some(bound)) => (1, bound),
        Ok(None) => (0, 0.),
        Err(SplineError::Invalid(_)) => (-1, 0.),
        Err(SplineError::TooLarge(_)) => (-2, 0.),
    };
    println!("{key}\t{code}\t{remaining}\t{bound:.17e}");
}

fn matched() {
    let point = |x, y, z| [x, y, z, 1.];
    let line = [point(0.,0.,0.), point(2.,0.,0.)];
    let deg_up = [line[0], point(1.,0.,0.), line[1]];
    let backwards = [line[1], point(1.,0.,0.), line[0]];
    let offset = [point(2.,0.,0.00055), point(1.,0.,0.00055), point(0.,0.,0.00055)];
    let bow = [line[0], point(1.,0.1,0.), line[1]];
    let straight = [(UNIT, curve(1,&LINE,&line))];
    let elevated = [(UNIT, curve(2,&QUADRATIC,&deg_up))];
    let bowed = [(UNIT, curve(2,&QUADRATIC,&bow))];
    let moved = [(UNIT, curve(2,&QUADRATIC,&offset))];
    let start = ([0.,0.5], curve(1,&LINE,&backwards[..2]));
    let end = ([0.5,1.], curve(1,&LINE,&backwards[1..]));
    let reversed = [end,start];
    let mixed_knots = [0.,0.,0.,0.5,0.5,1.,1.,1.];
    let mixed_weight = [point(0.,0.,0.), point(0.5,0.,0.), point(1.,0.,0.), point(1.5,0.,0.), point(2.,0.,0.)];
    let packed = [(UNIT,curve(2,&mixed_knots,&mixed_weight))];
    for (key, a, b, reversal, tolerance, budget) in [
        ("fitted-equal",&straight[..],&straight[..],[false,false],1e-8,200_000),
        ("fitted-both-reversed",&straight[..],&straight,[true,true],1e-8,200_000),
        ("fitted-elevated",&straight[..],&elevated,[false,false],1e-8,200_000),
        ("fitted-opposite-breaks",&straight[..],&reversed,[false,true],1e-8,200_000),
        ("fitted-reverse-first",&straight[..],&reversed,[true,false],1e-8,200_000),
        ("fitted-wrong-direction",&straight[..],&reversed,[false,false],1e-8,200_000),
        ("fitted-offset-pass",&straight[..],&moved,[false,true],0.0006,200_000),
        ("fitted-offset-refused",&straight[..],&moved,[false,true],0.0005,200_000),
        ("fitted-bow-refused",&straight[..],&bowed,[false,false],0.001,200_000),
        ("fitted-bow-subdivides",&straight[..],&bowed,[false,false],0.06,200_000),
        ("fitted-packed-breaks",&straight[..],&packed,[false,false],1e-8,200_000),
        ("fitted-depth-limit",&straight[..],&straight,[false,false],1e-180,200_000),
        ("fitted-early-budget",&straight[..],&straight,[false,false],1e-8,0),
        ("fitted-late-budget",&straight[..],&straight,[false,false],1e-8,80),
    ] {
        let mut work=budget;
        emit(key,rational_rim_gap(a,b,reversal,tolerance,&mut work),work);
    }
}

fn spline_comparison() {
    let clamped = [0.,0.,0.,0.,0.5,1.,1.,1.,1.];
    let packed_knots = [0.,0.,0.,0.,0.5,0.5,0.5,1.,1.,1.,1.];
    let [a,b,c,d,e] = [[0.,0.,0.,1.],[1.,2.,0.,0.5],[3.,4.,0.,1.],[5.,2.,0.,0.5],[6.,0.,0.,1.]];
    let midpoint = |a: [f64;4], b: [f64;4]| std::array::from_fn(|i| (a[i]+b[i])*0.5);
    let left=midpoint(b,c);
    let right=midpoint(c,d);
    let fit=[a,b,left,midpoint(left,right),right,d,e];
    let fitted=[(UNIT,curve(3,&packed_knots,&fit))];
    let native=[a,b,c,d,e];
    let mut shifted=native;
    shifted[2][1]+=0.01;
    for (key,controls,reversal,tolerance,budget) in [
        ("spline-insert",&native,[false,false],1e-8,200_000),
        ("spline-insert-reversed",&native,[true,true],1e-8,200_000),
        ("spline-wrong-direction",&native,[false,true],1e-8,200_000),
        ("spline-perturbed",&shifted,[false,false],0.0001,200_000),
        ("spline-insert-budget",&native,[false,false],1e-8,99),
    ] {
        let mut work=budget;
        emit(key,rational_rim_to_native_gap(&fitted,&curve(3,&clamped,controls),reversal,tolerance,&mut work),work);
    }
    let broken_knots=[0.,0.,0.5,0.5,1.,1.];
    let broken=[a,b,d,e];
    let mut work=1000;
    emit("spline-discontinuous",rational_rim_to_native_gap(&fitted,&curve(1,&broken_knots,&broken),
        [false,false],0.001,&mut work),work);
}

fn refusals() {
    let controls = [[0.,0.,0.,1.],[2.,0.,0.,1.]];
    let baseline=curve(1,&LINE,&controls);
    let valid=[(UNIT,baseline)];
    let gap=[([0.,0.4],baseline),([0.6,1.],baseline)];
    let overlap=[([0.,0.6],baseline),([0.4,1.],baseline)];
    let negative=[controls[0],[2.,0.,0.,-1.]];
    let large=[[f64::MAX,0.,0.,1.],[f64::MAX,0.,0.,1.]];
    let unpacked_knots=[0.,0.,0.,0.5,1.,1.,1.];
    let unpacked_controls=[controls[0];4];
    let wrong_knots=[1.,1.,2.,2.];
    let zero_knots=[0.,1.];
    let zero=[controls[0]];
    for (key, pieces, tolerance) in [
        ("refuse-empty",&[] as &[Piece],1e-8),
        ("refuse-gap",&gap,1e-8),
        ("refuse-overlap",&overlap,1e-8),
        ("refuse-negative-weight",&[(UNIT,curve(1,&LINE,&negative))],1e-8),
        ("refuse-nonunit",&[(UNIT,curve(1,&wrong_knots,&controls))],1e-8),
        ("refuse-unpacked",&[(UNIT,curve(2,&unpacked_knots,&unpacked_controls))],1e-8),
        ("refuse-zero-degree",&[(UNIT,curve(0,&zero_knots,&zero))],1e-8),
        ("refuse-overflow",&[(UNIT,curve(1,&LINE,&large))],1e-8),
        ("refuse-tolerance-nan",&valid,f64::NAN),
        ("refuse-tolerance-high",&valid,1.01),
    ] {
        let mut work=1000;
        emit(key,rational_rim_gap(pieces,&valid,[false,false],tolerance,&mut work),work);
    }
}

fn main() {
    matched();
    spline_comparison();
    refusals();
}
