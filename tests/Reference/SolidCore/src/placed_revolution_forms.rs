use solidcore::eval::{Curve, Frame, Surface, SurfaceEval, form};
use std::{error::Error, f64::consts::{FRAC_PI_2, TAU}};

type Domain = [[f64; 2]; 2];
const IDENTITY: [[f64; 4]; 4] = [
    [1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0],
];
const PLACEMENT: [[f64; 4]; 4] = [
    [-1.4, 0.3, 0.1, 0.25], [0.25, 1.1, -0.35, -0.125], [0.4, 0.0, 0.9, 0.0625], [2.0, -3.0, 0.75, 0.8],
];
const ORIGIN: [f64; 3] = [0.5, 0.25, -0.5];
const AXIS: [f64; 3] = [0.6, 0.0, 0.8];

pub fn run() -> Result<(), Box<dyn Error>> {
    let long = Curve::Line { start: [2.0, 0.0, 0.0], end: [2.0, 0.0, 1.0] };
    let pole = [0.95, 0.25, 0.1, 1.0];
    let weighted = Curve::RationalSpline {
        knots: vec![3., 3., 3., 5., 7., 7., 7.],
        homogeneous: vec![pole, [1.3, 0.26, 0.975, 0.65], [3.64, 1.82, 3.9, 1.3], [3.0, -0.1, 4.0, 1.0]],
    };
    let open = Curve::Spline {
        knots: vec![-2., -1., 0., 1., 2., 3., 4.],
        points: vec![[1., 0., 0.], [2., 1., 1.], [3., 1.5, 2.], [4., 2., 3.]],
    };
    let frame = Frame { origin: [3., 0., 0.], x_axis: [1., 0., 0.], y_axis: [0., 0., 1.] };
    let circle = Curve::Circle { frame: frame.clone(), radius: 0.6 };
    let ellipse = Curve::Ellipse { frame, radii: [0.8, 1.2] };
    let signed = Curve::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![[2., 0., 0., 1.], [-0.5, -0.2, -0.3, -0.2], [3., 0., 2., 1.]],
    };
    for (name, first) in [("long-u", false), ("long-v", true)] {
        let label = revolved(long.clone(), [0.; 3], [0., 0., 1.], IDENTITY, first);
        sample(name, &label, order([0., TAU], [0., 10.], first))?;
    }
    for (name, first) in [("rational-u", false), ("rational-v", true)] {
        let label = revolved(weighted.clone(), ORIGIN, AXIS, PLACEMENT, first);
        sample(name, &label, order([-0.65, 0.7], [3.25, 6.5], first))?;
    }
    sample("unclamped", &revolved(open, ORIGIN, AXIS, PLACEMENT, true), [[0.1, 1.9], [1.0, 2.4]])?;
    let c = revolved(circle, [0.; 3], [0., 0., 1.], PLACEMENT, true);
    let e = revolved(ellipse, [0.; 3], [0., 0., 1.], PLACEMENT, false);
    sample("circle", &c, [[-0.4, 0.8], [-0.6, 0.8]])?;
    sample("ellipse", &e, [[-0.6, 0.8], [1.0, 6.5]])?;
    sample("signed", &revolved(signed, [0.; 3], [0., 0., 1.], IDENTITY, false), [[0., 2.], [0.1, 0.9]])?;

    print!("invalid");
    for first in [false, true] {
        let label = revolved(long.clone(), [0.; 3], [0., 0., 1.], IDENTITY, first);
        for angular in [[0., 2. * TAU], [0., f64::INFINITY], [f64::NEG_INFINITY, 0.]] {
            print!("\t{}", u8::from(form::surface(&label, order(angular, [0., 10.], first)).is_some()));
        }
        for profile in [[1., 0.], [1., 1.], [f64::NAN, 1.], [0., f64::INFINITY]] {
            print!("\t{}", u8::from(form::surface(&label, order([0., TAU], profile, first)).is_some()));
        }
    }
    println!();

    let mut altered = IDENTITY;
    altered[0][3] = 0.25;
    print!("snap");
    for matrix in [IDENTITY, altered, PLACEMENT] {
        let label = revolved(long.clone(), [0.; 3], [0., 0., 1.], matrix, false);
        let (spline, domain) = form::surface_within(&label, [[0.1, FRAC_PI_2 + 1e-8], [0., 1.]], 1e-6).ok_or("snap")?;
        let Surface::RationalSpline { u_knots, .. } = &spline else { return Err("not a spline".into()) };
        print!("\t{:.17}\t{:.17}", domain[0][1], u_knots.last().unwrap());
    }
    println!();

    let zero = Curve::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![[2., 0., 0., 1.], [0.4, 1.3, 0.7, 0.], [3., 0., 2., 1.]],
    };
    let (zero_form, _) = form::surface(&revolved(zero, [0.; 3], [0., 0., 1.], PLACEMENT, false), [[0., 2.], [0.1, 0.9]])
        .ok_or("zero weight generation")?;
    let Surface::RationalSpline { homogeneous, .. } = &zero_form else { return Err("not a spline".into()) };
    println!("profile-kinds\t{}\t{}\t{}", u8::from(SurfaceEval::new(&c).is_ok()), u8::from(SurfaceEval::new(&e).is_ok()),
        u8::from(homogeneous.iter().flatten().flatten().all(|v| v.is_finite())));
    Ok(())
}

fn revolved(profile: Curve, origin: [f64; 3], axis: [f64; 3], matrix: [[f64; 4]; 4], forward: bool) -> Surface {
    Surface::PlacedRevolution { profile: Box::new(profile), origin, axis, matrix, forward }
}

fn order(angle: [f64; 2], profile: [f64; 2], profile_first: bool) -> Domain {
    if profile_first { [profile, angle] } else { [angle, profile] }
}

fn sample(name: &str, surface: &Surface, domain: Domain) -> Result<(), Box<dyn Error>> {
    let (spline, [[u0, u1], [v0, v1]]) = form::surface(surface, domain).ok_or_else(|| format!("build {name}"))?;
    let Surface::RationalSpline { u_knots, v_knots, homogeneous } = &spline else { return Err("not a spline".into()) };
    print!("{name}-net\t{u0:.17}\t{u1:.17}\t{v0:.17}\t{v1:.17}\t{}\t{}", u_knots.len(), v_knots.len());
    for value in u_knots.iter().chain(v_knots).chain(homogeneous.iter().flatten().flatten()) {
        print!("\t{value:.17}");
    }
    println!();
    let evaluator = SurfaceEval::new(&spline)?;
    print!("{name}-jets");
    for (s, t) in [(0.03, 0.14), (0.17, 0.79), (0.5, 0.4), (0.72, 0.64), (0.97, 0.92)] {
        let (u, v) = (u0 + s * (u1 - u0), v0 + t * (v1 - v0));
        let (p, du, dv) = evaluator.derivs(u, v).ok_or("form first derivatives")?;
        let (duu, duv, dvv) = evaluator.second(u, v).ok_or("form second derivatives")?;
        print!("\t{u:.17}\t{v:.17}");
        for vector in [p, du, dv, duu, duv, dvv] {
            print!("\t{:.17}\t{:.17}\t{:.17}", vector.x, vector.y, vector.z);
        }
    }
    println!();
    Ok(())
}
