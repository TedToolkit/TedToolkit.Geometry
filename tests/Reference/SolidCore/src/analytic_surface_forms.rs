use solidcore::eval::{Curve, Curve2, Frame, Surface, SurfaceEval, form, pcurve};
use std::{error::Error, f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU}};

type Domain = [[f64; 2]; 2];

pub fn run() -> Result<(), Box<dyn Error>> {
    let c = FRAC_1_SQRT_2;
    let frame = Frame { origin: [1.5, -2.0, 0.75], x_axis: [c, c, 0.0], y_axis: [-0.6 * c, 0.6 * c, 0.8] };
    let cylinder = Surface::Cylinder { frame: frame.clone(), radius: 5.0 };
    let cone = Surface::Cone { frame: frame.clone(), radius_at_origin: 4.0, half_angle: 0.3 };
    let sphere = Surface::Sphere { frame: frame.clone(), radius: 7.0 };
    let torus = Surface::Torus { frame: frame.clone(), major_radius: 10.0, minor_radius: 3.0, tube_start: 0.4 };
    let regular = [
        ("cylinder", &cylinder, [[0.2, 6.1], [-4.0, 9.0]]),
        ("cone", &cone, [[0.1, 4.0], [-2.0, 8.0]]),
        ("sphere", &sphere, [[0.3, 5.9], [-1.3, 1.2]]),
        ("torus", &torus, [[0.0, 6.2], [0.1, 6.0]]),
    ];
    for (name, label, chart) in regular {
        sample(name, form::surface(label, chart))?;
    }
    let axis = Frame { origin: [1.0, 2.0, 3.0], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] };
    let own = Surface::Torus { frame: axis, major_radius: 5.0, minor_radius: 1.5, tube_start: 0.0 };
    sample("torus-own", form::surface_on_own_arcs(&own, [[0.3, 1.2], [-2.9, 2.0]], 1e-3))?;
    sample("torus-own-whole", form::surface_on_own_arcs(&own, [[0.3, 1.2], [-FRAC_PI_2, -FRAC_PI_2 + TAU]], 1e-3))?;
    let wound = [[-0.35, 2.3 * TAU], [-0.25, 1.75]];
    sample("cylinder-wound", form::wound_surface(&cylinder, wound, 0.0))?;
    sample("cone-wound", form::wound_surface(&cone, wound, 0.0))?;
    let spindle = Surface::Torus { frame: frame.clone(), major_radius: 1.0, minor_radius: 2.0, tube_start: 0.4 };
    sample("spindle", form::surface(&spindle, [[-0.2, 0.8], [1.7, 2.7]]))?;
    let limiting = Surface::Cone { frame, radius_at_origin: 2.0, half_angle: 0.0 };
    sample("limiting-cone", form::surface(&limiting, [[-0.1, 0.9], [0.0, 3.0]]))?;

    print!("invalid");
    for (_, label, chart) in regular {
        let directions = if matches!(label, Surface::Torus { .. }) { 2 } else { 1 };
        for direction in 0..directions {
            for bad in [[0.0, 2.0 * TAU], [0.0, TAU * (1.0 + 2e-9)], [0.0, f64::INFINITY],
                [f64::NEG_INFINITY, 0.0], [-f64::MAX, f64::MAX], [f64::NAN, 1.0], [0.0, f64::NAN], [1.0, 1.0], [1.0, 0.0]] {
                let mut range = chart;
                range[direction] = bad;
                print!("\t{}\t{}\t{}", u8::from(form::surface(label, range).is_some()),
                    u8::from(form::surface_within(label, range, 1e-6).is_some()),
                    u8::from(form::surface_on_own_arcs(label, range, 1e-6).is_some()));
            }
        }
    }
    println!();
    print!("turns");
    for (_, label, chart) in regular {
        let mut reference = chart;
        reference[0] = [0.0, TAU];
        let plain = form::surface(label, reference);
        let own = form::surface_on_own_arcs(label, reference, 0.0);
        for width in [TAU * (1.0 - 0.5e-9), TAU, TAU * (1.0 + 0.5e-9)] {
            let mut range = chart;
            range[0] = [0.0, width];
            print!("\t{}\t{}", u8::from(form::surface(label, range) == plain),
                u8::from(form::surface_on_own_arcs(label, range, 0.0) == own));
        }
    }
    println!();
    print!("snap");
    let near = [[0.1, FRAC_PI_2 + 1e-8], [-1.0, 2.0]];
    for tol in [0.0, 1e-6] {
        let (spline, [[start, end], _]) = form::surface_within(&cylinder, near, tol).ok_or("snap")?;
        let Surface::RationalSpline { u_knots, .. } = spline else { return Err("not a spline".into()) };
        print!("\t{start:.17}\t{end:.17}\t{:.17}", u_knots.last().unwrap());
    }
    println!();
    trims()?;
    Ok(())
}

fn sample(name: &str, data: Option<(Surface, Domain)>) -> Result<(), Box<dyn Error>> {
    let (spline, [[u0, u1], [v0, v1]]) = data.ok_or_else(|| format!("make surface {name}"))?;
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
        let (p, du, dv) = evaluator.derivs(u, v).ok_or("surface first derivatives")?;
        let (duu, duv, dvv) = evaluator.second(u, v).ok_or("surface second derivatives")?;
        print!("\t{u:.17}\t{v:.17}");
        for vector in [p, du, dv, duu, duv, dvv] {
            print!("\t{:.17}\t{:.17}\t{:.17}", vector.x, vector.y, vector.z);
        }
    }
    println!();
    Ok(())
}

fn trims() -> Result<(), Box<dyn Error>> {
    let frame = Frame { origin: [0.0; 3], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] };
    let heights = [-0.25, 1.75];
    let angles: [f64; 2] = [-0.35, 0.42];
    let (surface, domain) = form::surface(&Surface::Cylinder { frame: frame.clone(), radius: 2.0 }, [angles, heights])
        .ok_or("cylinder patch")?;
    let ring = |z| {
        let mut f = frame.clone();
        f.origin[2] = z;
        form::curve(&Curve::Circle { frame: f, radius: 2.0 }, angles).unwrap()
    };
    let vertical = |angle: f64| {
        let (s, c) = angle.sin_cos();
        form::curve(&Curve::Line { start: [2.0 * c, 2.0 * s, 0.0], end: [2.0 * c, 2.0 * s, 1.0] }, heights).unwrap()
    };
    let edges = [ring(heights[0]), vertical(angles[1]), ring(heights[1]), vertical(angles[0])];
    let uses = edges.iter().enumerate().map(|(i, (curve, interval))| pcurve::EdgeUse {
        edge: i as u32, curve, interval: *interval, forward: i < 2, tolerance: 1e-7, given: None,
    }).collect();
    let found = pcurve::exact_pcurves(&surface, &[uses], 1e-7, Some(domain))?;
    print!("trims");
    for curve in &found[0] {
        let Some(Curve2::Spline { knots, points }) = curve else { return Err("expected an exact straight pcurve".into()) };
        for value in knots.iter().chain(points.iter().flatten()) {
            print!("\t{value:.17}");
        }
    }
    println!();
    Ok(())
}
