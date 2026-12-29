// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use std::f64::consts::{FRAC_PI_2, TAU};
use solidcore_ops::face_surface::{chart_parameters, eval_surface};
use solidcore_record::Vec3;
use solidcore_record::brep::{Curve, Frame, Surface};

const LINEAR: [[f64; 2]; 2] = [[-0.5, 5.7], [-2., 4.]];
const SQUARE: [[f64; 2]; 2] = [[0., 1.]; 2];

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn frame() -> Frame {
    Frame { origin: [3., -4., 2.], x_axis: [0., 1., 0.], y_axis: [0., 0., 1.] }
}

fn surface(name: &str) -> (Surface, [[f64; 2]; 2], Vec<[f64; 2]>) {
    let plane = Surface::Plane {
        origin: [2., -3., 4.], u_axis: [2., 0., 0.], v_axis: [0.5, 3., 0.],
    };
    let knots = vec![0., 0., 1., 1.];
    match name {
        "plane" => (plane, SQUARE, vec![[0.18, 0.72], [-2.1, 1.21]]),
        "tensor" => (Surface::RationalSpline {
            u_knots: knots.clone(), v_knots: knots.clone(),
            homogeneous: vec![vec![[0., 0., 0., 1.], [0., 2., 1., 2.]], vec![[2., 0., 0., 2.], [1., 1., 0.7, 1.]]],
        }, SQUARE, vec![[0.2, 0.74], [0.86, 0.15], [-0.1, 0.4]]),
        "closed-tensor" => (Surface::Spline {
            u_knots: vec![0., 0., 0.25, 0.5, 0.75, 1., 1.], v_knots: knots,
            points: [[1., 0.], [0., 1.], [-1., 0.], [0., -1.], [1., 0.]].into_iter()
                .map(|[x, y]| vec![[x, y, 0.], [x, y, 2.]]).collect(),
        }, SQUARE, vec![[0.18, 0.62], [2.18, 0.62], [-1.33, 0.8]]),
        "cylinder" => (Surface::Cylinder { frame: frame(), radius: 2.5 }, LINEAR,
            vec![[0.32, -2.], [1.3, 2.1], [TAU + 0.58, 4.], [-2.33, 4.5]]),
        "cone" => (Surface::Cone { frame: frame(), radius_at_origin: 2.5, half_angle: -0.31 }, LINEAR,
            vec![[0.8, -2.], [-1.5, 1.6], [TAU - 0.72, 4.], [0.45, -2.5]]),
        "sphere" => (Surface::Sphere { frame: frame(), radius: 4.5 }, [[0., TAU], [-FRAC_PI_2, FRAC_PI_2]],
            vec![[0., -FRAC_PI_2], [0.7, -1.1], [5.1, 0.], [2.3, 0.81], [3., FRAC_PI_2], [1.2, FRAC_PI_2 + 0.08]]),
        "torus" => (Surface::Torus { frame: frame(), major_radius: 5., minor_radius: 1.2, tube_start: 0.37 },
            [[0., TAU]; 2], vec![[0.11, 0.], [1.3, 0.47], [-0.8, TAU + 0.64], [2. * TAU + 0.3, 0.6 - 3. * TAU],
                [0.9, TAU - 1e-10], [0.9, TAU + 1e-10]]),
        _ => {
            let line = name == "line-profile";
            let forward = name != "angle-first";
            let profile = if line {
                Curve::Line { start: [2., 0., -2.], end: [3., 0., 7.] }
            } else {
                Curve::RationalSpline {
                    knots: vec![2., 2., 6., 6.], homogeneous: vec![[2., 0., -2., 1.], [6., 0., 14., 2.]],
                }
            };
            let profile = Box::new(profile);
            let profile_domain = if line { [0., 1.] } else { [2., 6.] };
            let uv = |s, a| if forward { [s, a] } else { [a, s] };
            (Surface::PlacedRevolution {
                profile, origin: [0., 0., 0.], axis: [0., 0., 2.],
                matrix: [[1.2, 0.2, 0., 0.], [0., 0.9, -0.1, 0.], [0., 0., 1.3, 0.], [8., 9., -10., 1.]],
                forward,
            }, if forward { [profile_domain, [0., TAU]] } else { [[0., TAU], profile_domain] },
                if line { vec![uv(-0.2, 0.7), uv(0.5, 1.1), uv(1.1, TAU + 0.21)] }
                else { vec![uv(2., 0.7), uv(3.4, 1.1), uv(6., TAU + 0.21), uv(6.3, 2.1)] })
        }
    }
}

fn observations(name: &str) {
    let (surface, domain, samples) = surface(name);
    let (evaluator, map) = eval_surface(&surface, domain).unwrap();
    let domain = solidcore::eval::plan::uv::domain(&evaluator);
    row(&format!("{name}-periods"), domain.period.map(|value| value.unwrap_or(0.)));
    let parameters: Vec<_> = samples.into_iter().map(|p| map.to_eval(p)).collect();
    row(&format!("{name}-mapped"), parameters.iter().flatten().copied());
    row(&format!("{name}-jets"), parameters.into_iter().flat_map(|[u, v]| {
        let (p, du, dv) = evaluator.derivs(u, v).unwrap();
        [p, du, dv].into_iter().flat_map(|value| [value.x, value.y, value.z])
    }));
}

fn projection(name: &str, at: [f64; 2], hint: Option<[f64; 2]>) {
    let (surface, domain, _) = surface(name);
    let (evaluator, map) = eval_surface(&surface, domain).unwrap();
    let [u, v] = map.to_eval(at);
    let p = evaluator.derivs(u, v).unwrap().0;
    let p = Vec3::new(p.x, p.y, p.z);
    let uv = chart_parameters(&evaluator, p, hint, 1e-8).unwrap();
    row(&format!("{name}-projection"), uv);
}

fn main() {
    for name in ["plane", "tensor", "closed-tensor", "cylinder", "cone", "sphere", "torus", "profile-first", "angle-first", "line-profile"] {
        observations(name);
    }
    projection("plane", [-2.1, 1.21], None);
    projection("tensor", [0.28, 0.61], None);
    projection("closed-tensor", [0.18, 0.62], Some([3.16, 0.59]));
    projection("cylinder", [0.32, 1.13], Some([-1.1, -2. * TAU + 0.3]));
    projection("sphere", [1.2, 0.49], Some([0.33, TAU + 1.3]));
    projection("torus", [1.3, 0.47], Some([-2.1, 2. * TAU + 1.25]));
    projection("angle-first", [0.35, 3.7], Some([TAU + 0.3, 3.81]));

    let (plane, _, _) = surface("plane");
    let (cylinder, _, _) = surface("cylinder");
    let projection_refusal = |s: &Surface, p| {
        let (evaluator, _) = eval_surface(s, LINEAR).unwrap();
        chart_parameters(&evaluator, p, None, 1e-6).is_none()
    };
    let (placed, domain, _) = surface("profile-first");
    let Surface::PlacedRevolution { origin, axis, matrix, forward, .. } = placed else { unreachable!() };
    let conic = Surface::PlacedRevolution {
        profile: Box::new(Curve::Circle { frame: frame(), radius: 2. }),
        origin, axis, matrix, forward,
    };
    row("refusals", [
        projection_refusal(&plane, Vec3::new(2., -3., 4.5)),
        projection_refusal(&cylinder, Vec3::new(3., -4., 2.)),
        eval_surface(&cylinder, [[0., TAU], [2., 2.]]).is_err(),
        eval_surface(&conic, domain).is_err(),
    ].map(f64::from));
}
