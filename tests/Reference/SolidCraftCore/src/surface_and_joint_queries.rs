// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays query/same_surface.rs, query/flush_contact.rs, and query/joint_offset.rs.

use solidcore_ops::body::{Body, make_box, make_cylinder};
use solidcore_ops::boolean::{BooleanOp, boolean};
use solidcore_ops::contact::flush_contact_points;
use solidcore_ops::face_surface::{Analytic, same_surface};
use solidcore_ops::joint_offset::{joint_offset_axes, joint_offset_map};

const O: [f64; 3] = [0.; 3];
const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const Z: [f64; 3] = [0., 0., 1.];

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn same(key: &str, a: Analytic, b: Analytic, tol: f64, center: [f64; 3], half: f64) {
    let lo = center.map(|x| x - half);
    let hi = center.map(|x| x + half);
    let encode = |got| match got { Ok(true) => 1., Ok(false) => 0., Err(_) => -1. };
    emit(key, [encode(same_surface(a, b, tol, lo, hi)), encode(same_surface(b, a, tol, lo, hi))]);
}

fn surface_cases() {
    let plane = |point, normal| Analytic::Plane { point, normal };
    let cylinder = |origin, axis, radius| Analytic::Cylinder { origin, axis, radius };
    let cone = |apex, axis, half_angle| Analytic::Cone { apex, axis, half_angle };
    let sphere = |centre, radius| Analytic::Sphere { centre, radius };
    let torus = |centre, axis, major, minor| Analytic::Torus { centre, axis, major, minor };
    let flat = plane(O, Z);
    let plane_tilt = plane(O, [0., 1e-8, 1.]);
    same("plane-flipped", flat, plane([5., -3., 0.], [0., 0., -2.]), 1e-9, O, 50.);
    same("plane-tilted-in", flat, plane_tilt, 5.1e-7, O, 50.);
    same("plane-tilted-out", flat, plane_tilt, 4.9e-7, O, 50.);
    let far_plane = plane(O, [-5e-8, 0., 1.]);
    same("plane-far-in", flat, far_plane, 5.1e-5, [1000., 0., 0.], 5.);
    same("plane-far-out", flat, far_plane, 1e-6, [1000., 0., 0.], 5.);
    let far = [1e6; 3];
    let a = plane(far, [1., 2., 2.]);
    let b = plane([1e6+1e-7, 1e6+2e-7, 1e6+2e-7], [4., 8., 8.]);
    same("plane-translated-in", a, b, 1e-6, far, 10.);
    same("plane-translated-out", a, b, 1e-7, far, 10.);
    same("plane-exact-zero-tol", a, a, 0., [1e9, -1e9, 1e9], 5.);
    same("plane-small-direction", plane(O, [1e-200, 0., 0.]), plane(O, X), 1e-9, O, 20.);
    same("plane-large-direction", plane(O, [1e200, 0., 0.]), plane(O, X), 1e-9, O, 20.);

    let tube = cylinder([1., 2., 0.], Z, 3.);
    same("cylinder-flipped", tube, cylinder([1., 2., -40.], [0., 0., -5.], 3.), 1e-9, O, 25.);
    same("cylinder-axis-in", tube, cylinder([1. + 2e-6, 2., 0.], Z, 3.), 3e-6, O, 25.);
    same("cylinder-axis-out", tube, cylinder([1. + 2e-6, 2., 0.], Z, 3.), 1e-6, O, 25.);
    same("cylinder-radius-in", tube, cylinder([1., 2., 0.], Z, 3. + 2e-6), 3e-6, O, 25.);
    same("cylinder-radius-out", tube, cylinder([1., 2., 0.], Z, 3. + 2e-6), 1e-6, O, 25.);
    let lean = cylinder(O, [5e-8, 0., 1.], 3.);
    same("cylinder-far-in", cylinder(O, Z, 3.), lean, 6e-5, [0., 0., 1000.], 5.);
    same("cylinder-far-out", cylinder(O, Z, 3.), lean, 1e-6, [0., 0., 1000.], 5.);
    let d = [1e-8, 0., 1.];
    same("cylinder-moved", cylinder(O, d, 5.), cylinder(d.map(|x| x * 1000.), d, 5.), 1e-9, O, 5.);
    same("cylinder-huge-axis", cylinder(O, [1e200, 0., 0.], 3.), cylinder(O, [-1., 0., 0.], 3.), 1e-9, O, 5.);

    let funnel = cone(O, Z, 0.5);
    same("cone-opposite-nappe", funnel, cone(O, [0., 0., -1.], 0.5), 1e-9, O, 10.);
    let wider = cone(O, Z, (0.5_f64.tan() + 1e-7).atan());
    same("cone-angle-in", funnel, wider, 1.01e-6, O, 10.);
    same("cone-angle-out", funnel, wider, 0.99e-6, O, 10.);
    same("cone-apex-out", funnel, cone([0., 0., 1e-5], Z, 0.5), 1e-6, O, 10.);
    same("cone-cylinder-out", funnel, cylinder(O, Z, 1.), 1e-3, O, 10.);
    same("cone-cylinder-zero", cone(O, Z, 0.), cylinder(O, Z, 0.), 0., O, 10.);
    let ball = sphere(O, 1.);
    same("sphere-center-in", ball, sphere([1e-6, 0., 0.], 1.), 2e-6, O, 10.);
    same("sphere-center-out", ball, sphere([1e-6, 0., 0.], 1.), 1e-7, O, 10.);
    same("sphere-radius-out", ball, sphere(O, 1. + 1e-6), 1e-7, O, 10.);
    let ring = torus(O, Y, 5., 1.);
    same("torus-flipped", ring, torus(O, [0., -1., 0.], 5., 1.), 1e-9, O, 10.);
    same("torus-center-out", ring, torus([0., 0., 1e-5], Y, 5., 1.), 1e-6, O, 10.);
    same("torus-major-out", ring, torus(O, Y, 5. + 1e-5, 1.), 1e-6, O, 10.);
    same("torus-minor-out", ring, torus(O, Y, 5., 1. + 1e-5), 1e-6, O, 10.);
    let a = torus(O, Z, 1000., 2.);
    let b = torus(O, [5e-8, 0., 1.], 1000., 2.);
    same("torus-far-in", a, b, 6e-5, [1000., 0., 0.], 5.);
    same("torus-far-out", a, b, 1e-6, [1000., 0., 0.], 5.);
    same("torus-as-sphere", torus(O, Z, 0., 1.), ball, 1e-9, O, 10.);
    same("torus-sphere-out", ring, ball, 1e-3, O, 10.);
    same("mixed-plane-sphere", flat, ball, 1., O, 1.);
    same("invalid-surface-direction", flat, plane(O, O), 1., O, 1.);
    same("invalid-surface-center", sphere([f64::NAN, 0., 0.], 1.), ball, 1., O, 1.);
    same("invalid-surface-angle", cone(O, Z, std::f64::consts::FRAC_PI_2), funnel, 1., O, 1.);
    same("invalid-surface-radius", cylinder(O, Z, f64::INFINITY), tube, 1., O, 1.);
    same("invalid-surface-box", flat, flat, 1., O, 0.);
    same("invalid-surface-tolerance", flat, flat, -1., O, 1.);
}

fn box_at(at: [f64; 3], size: [f64; 3]) -> Body { make_box(at, size).unwrap() }

fn flush_cases() {
    let target = box_at(O, [10.; 3]);
    for (key, origin, size) in [
        ("flush-box", [0., 10., 0.], [10.; 3]), ("flush-overlap", [5., 0., 0.], [10.; 3]),
        ("flush-near", [0., 10.001, 0.], [10.; 3]), ("flush-gap", [0., 10.003, 0.], [10.; 3]),
        ("flush-tangential", [30., 10., 0.], [10.; 3]), ("flush-small-face", [3., 10., 3.], [0.005, 1., 0.005]),
        ("flush-big-body", [0., 10., 0.], [1e7, 10., 10.]),
    ] {
        emit(key, flush_contact_points(&target, &box_at(origin, size)).unwrap().into_iter().flatten());
    }
    let cylinder = make_cylinder([5., 5., 10.], 3., 4.).unwrap();
    emit("flush-cylinder", flush_contact_points(&target, &cylinder).unwrap().into_iter().flatten());
    let base = box_at(O, [40., 10., 2.]);
    let at = |i| box_at([(1 + 3 * i) as f64, 2., 2.], [1., 1., 2.]);
    let mut tool = at(0);
    for i in 1..10 { tool = boolean(tool, at(i), BooleanOp::Union).unwrap().unwrap(); }
    emit("flush-limit", [flush_contact_points(&base, &tool).unwrap().len() as f64]);
}

fn offset_cases() {
    for (key, normal) in [
        ("axes-top", Z), ("axes-bottom", [0., 0., -3.]), ("axes-x", X), ("axes-y", [0., -1., 0.]),
        ("axes-tilted", [0.3, -0.4, 0.8]), ("axes-z-tie", [1., 1., 1.]), ("axes-x-tie", [1., 1., 0.]),
        ("axes-overflow", [1e200, 0., 0.]), ("invalid-axes-short", [1e-13, 0., 0.]), ("invalid-axes-zero", O),
        ("invalid-axes-nan", [f64::NAN, 0., 1.]),
    ] {
        match joint_offset_axes(normal) {
            Ok(axes) => emit(key, axes.into_iter().flatten()),
            Err(_) => emit(key, [-1.]),
        }
    }
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let up = [[0., 1., 0., 0.], [-1., 0., 0., 0.], [0., 0., 1., 0.], [5., 6., 7., 1.]];
    let turn = [[h, h, 0., 0.], [-h, h, 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]];
    let skew = [[1., 2., 1., 0.], [2., -1., 0., 0.], [0.3, -0.4, 0.8, 0.], [0., 0., 0., 1.]];
    for (key, frame, sense) in [("map-first", up, 1.), ("map-second", up, -1.), ("map-turned", turn, 1.),
        ("map-skew", skew, 2.), ("invalid-map-sense", skew, f64::INFINITY),
        ("invalid-map-axis", [[f64::INFINITY; 4]; 4], 1.), ("invalid-map-normal", [[0.; 4]; 4], 1.)] {
        match joint_offset_map(&frame, sense) {
            Ok(map) => emit(key, map.into_iter().flatten()),
            Err(_) => emit(key, [-1.]),
        }
    }
}

fn main() { surface_cases(); flush_cases(); offset_cases(); }
