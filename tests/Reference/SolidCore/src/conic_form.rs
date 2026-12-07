use solidcore::{
    Kernel,
    curve::{curve::CurveKind, from_parameters::{conic_on_form, record_of}},
    eval::{Curve, CurveEval, Frame, form},
};
use std::{error::Error, f64::consts::{FRAC_1_SQRT_2, TAU}};

pub fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let xy = frame([0.0; 3]);
    let center = frame([1.0, 2.0, 0.0]);
    let tilted = Frame { origin: [1.0, 2.0, 3.0], x_axis: [0.0, 0.0, 1.0], y_axis: [0.0, 1.0, 0.0] };
    let circle = Curve::Circle { frame: center.clone(), radius: 2.0 };
    let unit = Curve::Circle { frame: xy, radius: 1.0 };
    let ellipse = Curve::Ellipse { frame: tilted.clone(), radii: [3.0, 1.5] };
    let exact = quarter(&center, 2.0, 2.0);
    let Curve::RationalSpline { knots, homogeneous } = &exact else { unreachable!() };
    let mut off_plane = homogeneous.clone();
    for h in &mut off_plane {
        h[2] = 1e-9 * h[3];
    }
    let mut wrong_interior = homogeneous.clone();
    wrong_interior[1][0] += 1e-8;
    let reverse = homogeneous.iter().rev().copied().collect();
    let on_same_knots = |homogeneous| Curve::RationalSpline { knots: knots.clone(), homogeneous };
    let cases = [
        ("quarter", &circle, exact.clone()),
        ("tilted-ellipse", &ellipse, quarter(&tilted, 3.0, 1.5)),
        ("off-plane", &circle, on_same_knots(off_plane)),
        ("wrong-radius", &circle, quarter(&center, 2.0 + 1e-9, 2.0 + 1e-9)),
        ("wrong-interior", &circle, on_same_knots(wrong_interior)),
        ("reversed", &circle, on_same_knots(reverse)),
        ("backtracks-between-samples", &unit, reparameterized_unit_circle(0.02)),
        ("stationary-start", &unit, reparameterized_unit_circle(0.0)),
        ("stationary", &circle, on_same_knots(vec![homogeneous[0]; 3])),
        ("240-degrees", &unit, arcs(80.0, &[0.0, 1.0, 2.0, 3.0])),
        ("400-degrees", &unit, arcs(80.0, &[0.0, 1.0, 2.0, 3.0, 4.0, 5.0])),
        ("uneven-full-turn", &unit, arcs(90.0, &[0.0, 0.01, 0.02, 0.03, 1.0])),
    ];
    for (name, label, form) in cases {
        match conic_on_form(&kernel, label, &form) {
            Ok(curve) => {
                let CurveKind::Ellipse(conic) = curve.kind() else { return Err("expected a conic".into()) };
                let range = conic.base().natural_interval();
                let angle = conic.step_interval();
                let retained = record_of(&kernel, &curve, &range)?.nurbs.ok_or("conic lost its form")?;
                let evaluator = CurveEval::new(&form)?;
                print!("{name}\t1\t{:.17}\t{:.17}\t{:.17}\t{}", range.min(), range.max(), angle.max() - angle.min(),
                    u8::from(form == retained));
                for t in [range.min(), range.min() + (range.max() - range.min()) / 2.0, range.max()] {
                    let (point, derivative) = evaluator.derivs(t).ok_or("authored form evaluation failed")?;
                    print!("\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}",
                        point.x, point.y, point.z, derivative.x, derivative.y, derivative.z);
                }
                println!();
            }
            Err(error) => {
                let message = error.to_string();
                let reason = if message.contains("off the record's conic") { 1 }
                    else if message.contains("anticlockwise") { 2 }
                    else { return Err(format!("{name}: {error}").into()) };
                println!("{name}\t0\t{reason}");
            }
        }
    }
    for (index, [start, end]) in [
        [30.02_f64.to_radians(), 360.02_f64.to_radians()],
        [89.98_f64.to_radians(), 419.98_f64.to_radians()],
        [1.0, 6.5],
        [-2.5, -2.5 + TAU],
    ].into_iter().enumerate() {
        let (form, [a, b]) = form::curve(&circle, [start, end]).ok_or("could not cut the form to the arc")?;
        let curve = conic_on_form(&kernel, &circle, &form)?;
        let CurveKind::Ellipse(conic) = curve.kind() else { return Err("expected a conic".into()) };
        let interval = conic.base().natural_interval();
        let angle = conic.step_interval();
        if [interval.min(), interval.max()] != [a, b] {
            return Err("quarter-grid interval changed".into());
        }
        let mid = form::param(start + (end - start) / 2.0);
        print!("quarter-grid-{index}-geometry\t{a:.17}\t{mid:.17}\t{b:.17}\t{:.17}", angle.max() - angle.min());
        let evaluator = CurveEval::new(&form)?;
        for t in [a, mid, b] {
            let point = evaluator.point(t).ok_or("could not evaluate the quarter-grid form")?;
            print!("\t{:.17}\t{:.17}\t{:.17}", point.x, point.y, point.z);
        }
        println!();
        let Curve::RationalSpline { knots, homogeneous } = form else { return Err("expected a rational form".into()) };
        print!("quarter-grid-{index}-net\t{}", knots.len());
        for value in knots.iter().chain(homogeneous.iter().flatten()) {
            print!("\t{value:.17}");
        }
        println!();
    }
    Ok(())
}

fn frame(origin: [f64; 3]) -> Frame {
    Frame { origin, x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] }
}

fn quarter(frame: &Frame, rx: f64, ry: f64) -> Curve {
    let control = |x: f64, y: f64, w: f64| {
        let at = |i| (frame.origin[i] + x * frame.x_axis[i] + y * frame.y_axis[i]) * w;
        [at(0), at(1), at(2), w]
    };
    Curve::RationalSpline {
        knots: vec![8.0, 8.0, 8.0, 11.0, 11.0, 11.0],
        homogeneous: vec![control(rx, 0.0, 1.0), control(rx, ry, FRAC_1_SQRT_2), control(0.0, ry, 1.0)],
    }
}

// The pinned from_parameters tests build this exact quartic via s(t) = (t - a)².
fn reparameterized_unit_circle(a: f64) -> Curve {
    let squared = [a.powi(4), -4.0 * a.powi(3), 6.0 * a * a, -4.0 * a, 1.0];
    let s = [a * a, -2.0 * a, 1.0, 0.0, 0.0];
    let choose = |n: usize, k: usize| (0..k).fold(1.0, |r, i| r * (n - i) as f64 / (i + 1) as f64);
    let bernstein = |i, power: &[f64; 5]| (0..=i).map(|j| choose(i, j) / choose(4, j) * power[j]).sum::<f64>();
    let homogeneous = (0..5).map(|i| {
        let r = bernstein(i, &squared);
        [1.0 - r, 2.0 * bernstein(i, &s), 0.0, 1.0 + r]
    }).collect();
    Curve::RationalSpline {
        knots: vec![0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 1.0], homogeneous,
    }
}

fn arcs(degrees: f64, breaks: &[f64]) -> Curve {
    let half = (degrees / 2.0).to_radians();
    let (mut knots, mut homogeneous) = (vec![breaks[0]; 3], vec![[1.0, 0.0, 0.0, 1.0]]);
    for (i, &next) in breaks.iter().skip(1).enumerate() {
        let start = (degrees * i as f64).to_radians();
        let (s, c) = (start + half).sin_cos();
        homogeneous.push([c, s, 0.0, half.cos()]);
        let (s, c) = (start + 2.0 * half).sin_cos();
        homogeneous.push([c, s, 0.0, 1.0]);
        knots.extend([next; 2]);
    }
    knots.push(*breaks.last().unwrap());
    Curve::RationalSpline { knots, homogeneous }
}
