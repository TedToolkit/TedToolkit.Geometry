use solidcore::eval::{Curve, CurveEval, Frame, form};
use std::{error::Error, f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU}};

pub fn run() -> Result<(), Box<dyn Error>> {
    let c = FRAC_1_SQRT_2;
    let frame = Frame { origin: [1.5, -2.0, 0.75], x_axis: [c, c, 0.0], y_axis: [-0.6 * c, 0.6 * c, 0.8] };
    let circle = Curve::Circle { frame: frame.clone(), radius: 7.0 };
    let ellipse = Curve::Ellipse { frame, radii: [7.0, 3.0] };
    let past = 0.02_f64.to_radians();
    let ranges = [
        [1.0, 6.5], [-2.5, -2.5 + TAU], [30.02_f64.to_radians(), TAU + past],
        [FRAC_PI_2 - past, 4.5 * FRAC_PI_2], [0.2, 6.2], [2.0 * TAU - 0.6, 2.0 * TAU + 0.5],
    ];
    for (kind, curve) in [("circle", &circle), ("ellipse", &ellipse)] {
        for (index, range) in ranges.into_iter().enumerate() {
            sample(&format!("{kind}-{index}"), curve, range, true)?;
        }
    }
    sample("line", &Curve::Line { start: [2.0, -1.0, 3.0], end: [2.0, -1.0, 4.0] }, [-0.5, 1.5], false)?;
    print!("invalid");
    for range in [[0.0, 0.0], [1.0, 0.0], [0.0, TAU + 1e-6], [f64::NAN, 1.0], [0.0, f64::INFINITY],
        [0.0, TAU + 3e-9]] {
        print!("\t{}", u8::from(form::curve(&circle, range).is_some()));
    }
    println!();
    Ok(())
}

fn sample(name: &str, label: &Curve, [min, max]: [f64; 2], conic: bool) -> Result<(), Box<dyn Error>> {
    let (curve, [a, b]) = form::curve(label, [min, max]).ok_or("make an analytic form")?;
    let (knots, controls) = match &curve {
        Curve::RationalSpline { knots, homogeneous } => (knots, homogeneous.clone()),
        Curve::Spline { knots, points } => (knots, points.iter().map(|p| [p[0], p[1], p[2], 1.0]).collect()),
        _ => return Err("expected a spline form".into()),
    };
    print!("{name}-net\t{a:.17}\t{b:.17}\t{}", knots.len());
    for value in knots.iter().chain(controls.iter().flatten()) {
        print!("\t{value:.17}");
    }
    println!();
    let evaluator = CurveEval::new(&curve)?;
    print!("{name}-jets");
    for fraction in [0.0, 0.125, 0.3, 0.5, 0.7, 0.875, 1.0] {
        let t = if fraction == 1.0 { max } else { min + fraction * (max - min) };
        let p = if conic { form::param(t).clamp(a, b) } else { t };
        let angle = if conic { form::angle(p) } else { p };
        let (point, derivative) = evaluator.derivs(p).ok_or("evaluate an analytic form")?;
        let curvature = evaluator.jet(p).ok_or("evaluate curvature of a form")?.curvature;
        for value in [t, p, angle, point.x, point.y, point.z, derivative.x, derivative.y, derivative.z,
            curvature.x, curvature.y, curvature.z] {
            print!("\t{value:.17}");
        }
    }
    println!();
    Ok(())
}
