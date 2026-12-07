// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::eval::{Frame, Surface};
use solidcore::surface::from_parameters::from_parameters;
use solidcore::Kernel;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, TAU};

fn main() {
    let kernel = Kernel::default();
    let frame = Frame { origin: [1., 2., 3.], x_axis: [0.6, 0.8, 0.], y_axis: [0., 0., 1.] };
    let plane = Surface::Plane { origin: [1., -2., 3.], u_axis: [2., 0., 0.], v_axis: [0., 0., -3.] };
    let through = Surface::PlaneThrough {
        origin: [1., -2., 3.], u_point: [3., -2., 3.], v_point: [1., -2., 0.],
    };
    let skew = Surface::Plane { origin: [1., -2., 3.], u_axis: [2., 0., 0.], v_axis: [1., 0., -3.] };
    let cylinder = Surface::Cylinder { frame: frame.clone(), radius: 2. };
    let cone = Surface::Cone { frame: frame.clone(), radius_at_origin: 2., half_angle: FRAC_PI_4 };
    let raised = Surface::Cone { frame: frame.clone(), radius_at_origin: -2., half_angle: FRAC_PI_4 };
    let shrinking = Surface::Cone { frame: frame.clone(), radius_at_origin: 2., half_angle: -FRAC_PI_4 };
    let sphere = Surface::Sphere { frame: frame.clone(), radius: 2. };
    let torus = Surface::Torus { frame: frame.clone(), major_radius: 4., minor_radius: 1.5, tube_start: 0.75 };
    let shifted_phase = Surface::Torus {
        frame: frame.clone(), major_radius: 4., minor_radius: 1.5, tube_start: TAU + 0.75,
    };
    let spindle = Surface::Torus { frame: frame.clone(), major_radius: 1., minor_radius: 2., tube_start: 0.75 };
    let skew_frame = Surface::Cylinder {
        frame: Frame { y_axis: [0.1, 0., 1.], ..frame },
        radius: 2.,
    };
    let spline = Surface::Spline {
        u_knots: vec![0., 0., 1., 1.], v_knots: vec![2., 2., 4., 4.],
        points: vec![vec![[0., 0., 0.], [0., 2., 0.5]], vec![[1., 0., 1.], [1., 2., 2.]]],
    };
    let rational = |weight| Surface::RationalSpline {
        u_knots: vec![0., 0., 1., 1.], v_knots: vec![2., 2., 4., 4.],
        homogeneous: vec![
            vec![[0., 0., 0., weight], [0., 1., 0.25, 0.5]],
            vec![[2., 0., 2., 2.], [1., 2., 2., 1.]],
        ],
    };
    let partial = [[0.3, 1.7], [-1.25, 2.5]];
    let spline_box = [[0.2, 0.9], [2.25, 3.5]];
    for (key, record, rect) in [
        ("plane", &plane, partial), ("plane-through", &through, partial), ("plane-skew", &skew, partial),
        ("cylinder", &cylinder, partial),
        ("cylinder-turn", &cylinder, [[-0.3, TAU - 0.3], [1., 3.]]),
        ("cylinder-too-wide", &cylinder, [[-0.3, TAU - 0.29], [1., 3.]]),
        ("cone-apex", &cone, [[0.3, 1.7], [-2., 2.]]),
        ("cone-past-apex", &cone, [[0.3, 1.7], [-2.001, 2.]]),
        ("cone-negative-origin", &raised, [[0.3, 1.7], [2.5, 4.]]),
        ("cone-shrinking", &shrinking, partial),
        ("sphere", &sphere, [[-0.2, 1.5], [-FRAC_PI_2, FRAC_PI_2]]),
        ("sphere-past-pole", &sphere, [[-0.2, 1.5], [-FRAC_PI_2, FRAC_PI_2 + 0.001]]),
        ("torus", &torus, [[0.3, 1.7], [-2.4, 2.8]]),
        ("torus-shifted-phase", &shifted_phase, [[0.3, 1.7], [-2.4, 2.8]]),
        ("torus-spindle", &spindle, [[0.3, 1.7], [-2.4, 2.8]]),
        ("torus-wide-tube", &torus, [[0.3, 1.7], [-2.4, 4.]]),
        ("spline", &spline, spline_box),
        ("spline-outside", &spline, [[-0.01, 0.9], [2.25, 3.5]]),
        ("rational", &rational(1.), spline_box), ("rational-signed", &rational(-1.), spline_box),
        ("frame-skew", &skew_frame, partial), ("reversed", &cylinder, [[1.7, 0.3], [-1.25, 2.5]]),
        ("ball-patch", &Surface::BallPatch { center: [0.; 3], radius: 2. }, partial),
    ] {
        let Ok((surface, _)) = from_parameters(&kernel, record, rect) else {
            println!("{key}\t0");
            continue;
        };
        print!("{key}\t1");
        for su in [0., 0.5, 1.] {
            for sv in [0., 0.5, 1.] {
                let [[u0, u1], [v0, v1]] = rect;
                let u: f64 = u0 + su * (u1 - u0);
                let v: f64 = v0 + sv * (v1 - v0);
                let step = match key {
                    "plane" | "plane-through" => [2. * u, 3. * v],
                    "cylinder" | "cylinder-turn" | "cone-apex" | "cone-negative-origin" =>
                        [u.to_degrees(), v - v0],
                    "sphere" => [u.to_degrees(), v.to_degrees()],
                    "torus" | "torus-spindle" => [u.to_degrees(), (v + 0.75).to_degrees()],
                    "torus-shifted-phase" => [u.to_degrees(), (v + (TAU + 0.75)).to_degrees()],
                    _ => [u, v],
                };
                let uv = surface.convert_uv_from_step_to_nurbs(&kernel, solidcore::Point2::new(step[0], step[1])).unwrap();
                let point = surface.evaluate_point(&kernel, uv).unwrap();
                print!("\t{u:.17e}\t{v:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
            }
        }
        println!();
    }
}
