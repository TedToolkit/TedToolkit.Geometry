use solidcore::{
    SolidError,
    eval::{Curve, CurveEval, pcurve::restart_curve},
};
use std::error::Error;

const DECIMALS: [[f64; 3]; 4] = [
    [0.1, -0.2, 0.3],
    [0.1, -0.2, 0.],
    [1e8, 0.1, 1e-8],
    [1e-100, -2e-100, 3e-100],
];

fn knots() -> Vec<f64> {
    vec![2., 2., 2., 5., 5., 8., 8., 8.]
}

fn weighted([x, y, z]: [f64; 3], weight: f64) -> Curve {
    Curve::RationalSpline {
        knots: knots(),
        homogeneous: vec![
            [x * weight, y * weight, z * weight, weight],
            [3., 6., 0., 3.],
            [4., 0., 0., 2.],
            [1., -2., 0., 1.],
            [x, y, z, 1.],
        ],
    }
}

pub fn run() -> Result<(), Box<dyn Error>> {
    let rational = Curve::RationalSpline {
        knots: knots(),
        homogeneous: vec![
            [2., 0., 0., 2.],
            [2., 4., 0., 2.],
            [4., 0., 0., 2.],
            [1., -2., 0., 1.],
            [1., 0., 0., 1.],
        ],
    };
    let spline = Curve::Spline {
        knots: knots(),
        points: vec![[0., 0., 0.], [1., 2., 0.], [2., 0., 0.], [1., -2., 0.], [0., 0., 0.]],
    };
    let square = vec![[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.], [0., 0., 0.]];
    let polyline = Curve::Polyline { points: square.clone() };
    for (name, curve, cuts) in [
        ("weighted", &rational, [4.25, 5.]),
        ("spline", &spline, [4.25, 5.]),
        ("polyline", &polyline, [1.25, 2.]),
    ] {
        observe(&format!("{name}-cut"), curve, cuts[0])?;
        observe(&format!("{name}-knot"), curve, cuts[1])?;
    }
    let mut points = square;
    points.push([1., 0., 0.]);
    let unclamped = Curve::Spline {
        knots: vec![-2., -1., 0., 1., 2., 3., 4., 5., 6.],
        points,
    };
    observe("unclamped", &unclamped, 0.5)?;

    for (index, p) in DECIMALS.into_iter().enumerate() {
        let curve = weighted(p, 3.);
        observe(&format!("decimal-{index}-span"), &curve, 4.25)?;
        observe(&format!("decimal-{index}-knot"), &curve, 5.)?;
    }
    errors(&polyline);
    randomized()?;
    Ok(())
}

fn observe(name: &str, source: &Curve, start: f64) -> Result<(), Box<dyn Error>> {
    let rotated = restart_curve(source, start)?;
    let (degree, knots) = match &rotated {
        Curve::Spline { knots, points } => (knots.len() - points.len() - 1, knots),
        Curve::RationalSpline { knots, homogeneous } => (knots.len() - homogeneous.len() - 1, knots),
        _ => return Err("expected a restarted spline".into()),
    };
    let eval = CurveEval::new(&rotated)?;
    let end = *knots.last().ok_or("domain end")?;
    print!("{name}\t{degree}\t{start:.17e}\t{end:.17e}\t{}", knots.len());
    for k in knots {
        print!("\t{k:.17e}");
    }
    for i in 0..=16 {
        let t = if i == 16 { end } else { start + (end - start) * i as f64 / 16. };
        let (p, d) = eval.derivs(t).ok_or("restarted curve jets")?;
        print!(
            "\t{t:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            p.x, p.y, p.z, d.x, d.y, d.z
        );
    }
    println!();
    Ok(())
}

fn errors(closed: &Curve) {
    let line = Curve::Line { start: [0.; 3], end: [1.; 3] };
    let open = Curve::Polyline { points: vec![[0., 0., 0.], [1., 1., 0.], [0., 1e-8, 0.]] };
    let malformed = Curve::Spline { knots: vec![0., 1.], points: vec![[0.; 3], [1.; 3]] };
    let negative = Curve::RationalSpline {
        knots: vec![0., 0., 1., 2., 2.],
        homogeneous: vec![[0., 0., 0., 1.], [1., 1., 0., -1.], [0., 0., 0., 1.]],
    };
    let overflow = Curve::RationalSpline {
        knots: vec![0., 0., 1., 2., 2.],
        homogeneous: vec![[f64::MAX, 0., 0., 0.5], [1., 1., 0., 1.], [f64::MAX, 0., 0., 0.5]],
    };
    print!("errors");
    for (curve, start) in [
        (&line, 0.5), (closed, 0.), (closed, 4.), (closed, f64::NAN),
        (&open, 1.), (&malformed, 0.5), (&negative, 0.5), (&overflow, 0.5),
    ] {
        let value = match restart_curve(curve, start) {
            Err(SolidError::Unsupported {..}) => 1,
            Err(SolidError::InvalidInput {..}) => 2,
            Err(_) => 3,
            Ok(_) => 0,
        };
        print!("\t{value}");
    }
    println!();
}

fn randomized() -> Result<(), Box<dyn Error>> {
    let mut state = 0x6a09_e667_f3bc_c909_u64;
    let mut coordinate = || {
        state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        let v = f64::from_bits(0x3ff0_0000_0000_0000 | (state >> 12)) - 0.75;
        if state & 1 == 0 { v } else { -v }
    };
    let mut rounding = [0; 2];
    let (mut accepted, mut refused) = (0, 0);
    for scale in [1e-100, 1., 1e100] {
        for _ in 0..64 {
            let p = [coordinate() * scale, coordinate() * scale, coordinate() * scale];
            for (i, w) in [std::f64::consts::FRAC_1_SQRT_2, 3.].into_iter().enumerate() {
                rounding[i] += usize::from(p.iter().any(|x| x * w / w != *x));
                let curve = weighted(p, w);
                for start in [4.25, 5.] {
                    restart_curve(&curve, start)?;
                    accepted += 1;
                }
                for axis in 0..3 {
                    let Curve::RationalSpline { mut homogeneous, knots } = curve.clone() else { unreachable!() };
                    homogeneous.last_mut().unwrap()[axis] += p[axis].abs() * f64::EPSILON * 64.;
                    refused += usize::from(restart_curve(&Curve::RationalSpline { knots, homogeneous }, 4.25).is_err());
                }
            }
        }
    }
    println!("randomized\t{accepted}\t{refused}\t{}\t{}", rounding[0], rounding[1]);
    Ok(())
}
