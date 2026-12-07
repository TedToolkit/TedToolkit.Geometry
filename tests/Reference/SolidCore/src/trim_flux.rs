use solidcore::eval::{
    Curve2,
    pcurve::{eval, eval_d1, flux_pieces},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let rational = Curve2::RationalSpline {
        knots: vec![0., 0., 1., 2., 2.],
        homogeneous: vec![[0., 0., 1.], [2., 2., 2.], [2., 0., 1.]],
    };
    let periodic = Curve2::Spline {
        knots: vec![-2., -1., 0., 1., 2., 3., 4.],
        points: zigzag(4),
    };
    let malformed = Curve2::Spline {
        knots: vec![0., 1.],
        points: vec![[0., 0.], [1., 0.]],
    };
    for (name, curve) in [
        ("linear", polynomial(2, 1)),
        ("rational-linear", rational),
        ("cubic", polynomial(3, 3)),
        ("periodic", periodic),
        ("at-limit", polynomial(32, 3)),
        ("over-limit", polynomial(40, 3)),
        ("malformed", malformed),
    ] {
        let intervals = flux_pieces(&curve);
        print!("{name}\t{}", u8::from(intervals.is_some()));
        for [start, end] in intervals.into_iter().flatten() {
            print!("\t{start:.17e}\t{end:.17e}");
        }
        println!();
    }

    let w = std::f64::consts::FRAC_1_SQRT_2;
    let quarter = Curve2::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![[1., 0., 1.], [w, w, w], [0., 1., 1.]],
    };
    let unclamped = Curve2::Spline {
        knots: vec![0., 1., 2., 3.],
        points: vec![[0., 0.], [1., 0.]],
    };
    let nonfinite = Curve2::Spline {
        knots: vec![0., 0., 1., 1.],
        points: vec![[0., 0.], [f64::INFINITY, 0.]],
    };
    let zero_weight = Curve2::RationalSpline {
        knots: vec![0., 0., 1., 1.],
        homogeneous: vec![[1., 0., 1.], [1., 0., -1.]],
    };
    observe_jets("jet-quarter", &quarter, &[0., 0.5, 1.])?;
    observe_jets("jet-unclamped", &unclamped, &[1., 1.5, 2.])?;
    print!("jet-errors");
    for (curve, t) in [
        (&quarter, -0.1),
        (&quarter, 1.1),
        (&quarter, f64::NAN),
        (&unclamped, 2.5),
        (&nonfinite, 0.5),
        (&zero_weight, 0.5),
    ] {
        print!("\t{}\t{}", u8::from(eval(curve, t).is_some()), u8::from(eval_d1(curve, t).is_some()));
    }
    println!();
    Ok(())
}

fn polynomial(spans: usize, degree: usize) -> Curve2 {
    let mut knots = vec![0.; degree];
    knots.extend((0..=spans).map(|i| i as f64));
    knots.extend(std::iter::repeat_n(spans as f64, degree));
    Curve2::Spline { knots, points: zigzag(spans + degree) }
}

fn zigzag(count: usize) -> Vec<[f64; 2]> {
    (0..count).map(|i| [i as f64, (i % 2) as f64]).collect()
}

fn observe_jets(name: &str, curve: &Curve2, parameters: &[f64]) -> Result<(), Box<dyn Error>> {
    print!("{name}");
    for &t in parameters {
        let [x, y] = eval(curve, t).ok_or("missing UV point")?;
        let ([u, v], [du, dv]) = eval_d1(curve, t).ok_or("missing UV jet")?;
        print!("\t{t:.17e}\t{x:.17e}\t{y:.17e}\t{u:.17e}\t{v:.17e}\t{du:.17e}\t{dv:.17e}");
    }
    println!();
    Ok(())
}
