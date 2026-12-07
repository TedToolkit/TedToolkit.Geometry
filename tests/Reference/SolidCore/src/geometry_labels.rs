// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::eval::label::{curve_natural, Natural as KernelNatural};
use solidcore_ops::label::{edge_curve_interval, form_turns, surface_natural};
use solidcore_record::brep::{Curve, Edge, Face, Frame, Natural, Surface};

pub fn run() -> Result<(), Box<dyn std::error::Error>> {
    let frame = Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    let cylinder = Surface::Cylinder { frame: frame.clone(), radius: 2. };
    let cone = Surface::Cone { frame: frame.clone(), radius_at_origin: 2.5, half_angle: 0.24 };
    let narrow = Surface::Cone { frame: frame.clone(), radius_at_origin: 2.5, half_angle: 1e-13 };
    let sphere = Surface::Sphere { frame: frame.clone(), radius: 2. };
    let torus = Surface::Torus { frame: frame.clone(), major_radius: 4., minor_radius: 0.5, tube_start: 0. };
    let spindle = Surface::Torus { frame: frame.clone(), major_radius: 1., minor_radius: 2., tube_start: 0. };
    let ball = Surface::BallPatch { center: [3.; 3], radius: 2. };
    let plane = Surface::PlaneThrough { origin: [0.; 3], u_point: [1., 0., 0.], v_point: [0., 0., 1.] };
    let spline = Surface::Spline {
        u_knots: vec![0., 2., 5., 7.], v_knots: vec![-5., -3., 4., 6.],
        points: vec![vec![[0., 0., 0.], [0., 1., 0.]], vec![[1., 0., 0.], [1., 1., 0.]]],
    };
    let label_frame = Frame { origin: [1., -2., 3.], x_axis: [0., 1., 0.], y_axis: [0., 0., 1.] };
    let circle = Curve::Circle { frame: label_frame.clone(), radius: 2.5 };
    let ellipse = Curve::Ellipse { frame: label_frame.clone(), radii: [3., 1.5] };
    let polyline = Curve::Polyline { points: vec![[1., 0., 0.], [1., 2., 1.], [1., 3., 3.]] };
    let placed = |profile: Curve, forward| Surface::PlacedRevolution {
        profile: Box::new(profile), origin: [0.; 3], axis: [0., 0., 1.], forward,
        matrix: [[1.,0.,0.,0.], [0.,1.,0.,0.], [0.,0.,1.,0.], [0.,0.,0.,1.]],
    };
    for (name, surface) in [
        ("plane", plane.clone()), ("cylinder", cylinder.clone()), ("cone", cone.clone()),
        ("negative-cone", Surface::Cone { frame: frame.clone(), radius_at_origin: 2.5, half_angle: -0.24 }),
        ("narrow-cone", narrow.clone()),
        ("zero-cone", Surface::Cone { frame: frame.clone(), radius_at_origin: 2.5, half_angle: 0. }),
        ("sphere", sphere.clone()), ("torus", torus.clone()), ("spindle", spindle.clone()), ("ball", ball.clone()), ("spline", spline),
        ("placed-profile-first", placed(polyline.clone(), true)), ("placed-angle-first", placed(polyline.clone(), false)),
        ("placed-ellipse", placed(ellipse.clone(), false)),
    ] {
        print!("domain-{name}");
        for range in surface_natural(&surface) {
            print_range(range);
        }
        println!();
        if matches!(name, "placed-profile-first" | "placed-angle-first") {
            let profile_first = name == "placed-profile-first";
            let uv = if profile_first { [1.5, std::f64::consts::FRAC_PI_2] } else { [std::f64::consts::FRAC_PI_2, 1.5] };
            // Read the original polyline for the label query, then use its exact degree-one form for the native evaluator.
            let Curve::Polyline { points } = &polyline else { return Err("expected a polyline profile".into()) };
            let exact = placed(Curve::Spline { knots: vec![0., 0., 1., 2., 2.], points: points.clone() }, profile_first);
            let definition = solidcore_convert::surface(&exact)?;
            let evaluator = solidcore::eval::SurfaceEval::new(&definition)?;
            let (point, du, dv) = evaluator.derivs(uv[0], uv[1]).ok_or("placed profile did not evaluate")?;
            print!("placed-point-{name}");
            for vector in [point, du, dv] {
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", vector.x, vector.y, vector.z);
            }
            println!();
        }
    }
    for (name, curve) in [
        ("line", Curve::Line { start: [0.; 3], end: [1., 0., 0.] }),
        ("circle", circle.clone()), ("polyline", polyline.clone()),
        ("intersection", Curve::SurfaceIntersection {
            surfaces: [Box::new(plane.clone()), Box::new(cylinder.clone())],
            leader: Box::new(polyline), tolerance: 1e-6,
        }),
    ] {
        print!("curve-{name}");
        let range = match curve_natural(&solidcore_convert::curve(&curve)?) {
            KernelNatural::Periodic => Natural::Periodic,
            KernelNatural::Range(a, b) => Natural::Range(a, b),
        };
        print_range(range);
        println!();
    }

    let points = |angle: f64, radii: [f64; 2]| {
        let (s, c) = angle.to_radians().sin_cos();
        [1., -2. + radii[0] * c, 3. + radii[1] * s]
    };
    let form = |first, last, radii| Curve::Spline {
        knots: vec![2., 2., 5., 5.], points: vec![points(first, radii), points(last, radii)],
    };
    for (name, curve, nurbs, interval) in [
        ("circle-seam", circle.clone(), Some(form(325., 43., [2.5; 2])), [2., 5.]),
        ("ellipse-seam", ellipse.clone(), Some(form(305., 81., [3., 1.5])), [2., 5.]),
        ("full-turn", circle.clone(), Some(Curve::Spline { knots: vec![2., 2., 3., 5., 5.],
            points: vec![points(73., [2.5; 2]), points(253., [2.5; 2]), points(73., [2.5; 2])] }), [2., 5.]),
        ("native-chart", circle, None, [-0.4, 3.]),
        ("zero-weight", ellipse, Some(Curve::RationalSpline {
            knots: vec![2., 2., 5., 5.], homogeneous: vec![[1., 0., 0., 0.], [2., 0., 0., 0.]],
        }), [2., 5.]),
    ] {
        let edge = Edge { curve, nurbs, interval, vertices: [0, 1], tolerance: 0., uses: vec![] };
        let value = edge_curve_interval(&edge);
        let [a, b] = value.unwrap_or([0.; 2]);
        println!("edge-{name}\t{}\t{a:.17e}\t{b:.17e}", u8::from(value.is_some()));
    }

    for (name, surface, point, du, dv) in [
        ("cylinder-out", cylinder.clone(), [2.,0.,0.], [0.,1.,0.], [0.,0.,1.]),
        ("cylinder-in", cylinder.clone(), [2.,0.,0.], [0.,0.,1.], [0.,1.,0.]),
        ("cone-out", cone, [2.5,0.,0.], [0.,1.,0.], [0.,0.,1.]),
        ("narrow-in", narrow, [2.5,0.,0.], [0.,0.,1.], [0.,1.,0.]),
        ("sphere-in", sphere, [0.,0.,2.], [0.,1.,0.], [1.,0.,0.]),
        ("ball-out", ball, [3.,3.,5.], [1.,0.,0.], [0.,1.,0.]),
        ("torus-inner", torus.clone(), [3.5,0.,0.], [0.,1.,0.], [0.,0.,1.]),
        ("torus-axis", torus, [0.;3], [0.,1.,0.], [0.,0.,1.]),
        ("spindle-out", spindle, [3.,0.,0.], [0.,1.,0.], [0.,0.,1.]),
        ("plane-label", plane, [2.,0.,0.], [0.,1.,0.], [0.,0.,1.]),
        ("zero-normal", cylinder.clone(), [2.,0.,0.], [0.,1.,0.], [0.,1.,0.]),
    ] {
        let at = |u, v| std::array::from_fn(|i| point[i] + u * du[i] + v * dv[i]);
        let nurbs = Surface::Spline { u_knots: vec![0.,0.,1.,1.], v_knots: vec![0.,0.,1.,1.],
            points: vec![vec![at(-0.5,-0.5), at(-0.5,0.5)], vec![at(0.5,-0.5), at(0.5,0.5)]] };
        let face = Face { surface, nurbs: Some(nurbs), domain: [[0.,1.],[0.,1.]], loops: vec![] };
        print_turn(name, form_turns(&face));
    }
    let face = Face { surface: cylinder, nurbs: None, domain: [[0.,1.],[0.,1.]], loops: vec![] };
    print_turn("no-form", form_turns(&face));
    Ok(())
}

fn print_range(range: Natural) {
    fn bound(value: f64) -> (i8, f64) {
        if value.is_finite() { (0, value) }
        else { (if value.is_sign_negative() { -1 } else { 1 }, 0.) }
    }
    match range {
        Natural::Periodic => print!("\t1\t0\t0\t0\t{:.17e}", std::f64::consts::TAU),
        Natural::Range(a, b) => {
            let (a_kind, a_value) = bound(a);
            let (b_kind, b_value) = bound(b);
            print!("\t0\t{a_kind}\t{a_value:.17e}\t{b_kind}\t{b_value:.17e}");
        }
    }
}

fn print_turn(name: &str, turn: Option<bool>) {
    let value = turn.map_or(-1, i32::from);
    println!("turn-{name}\t{value}");
}
