// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::extended_levels::{Carried, extended_levels};
use solidcore_ops::hole_spacing::{Pattern, spacing};

const O: [f64; 3] = [0., 0., 0.];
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

fn levels(key: &str, surface: Carried, origin: [f64; 3], u: [f64; 3], v: [f64; 3], points: &[[f64; 3]]) {
    if let Some(values) = extended_levels(&surface, origin, u, v, points) {
        emit(key, [1.].into_iter().chain(values));
    } else {
        emit(key, [0.]);
    }
}

fn level_cases() {
    let three = [[3., 0., 0.]];
    levels("level-plane", Carried::Plane { point: [0.,0.,7.], normal: Z }, O, X, Y, &three);
    levels("level-near-parallel", Carried::Plane { point: Z, normal: [1.,0.,1e-10] }, O, X, Y, &[O]);
    levels("level-in-plane", Carried::Plane { point: O, normal: X }, O, X, Y, &[O]);
    let cylinder = Carried::Cylinder { origin: O, axis: Y, radius: 5. };
    levels("level-cylinder", cylinder, O, X, Y, &three);
    levels("level-generator", cylinder, O, Z, X, &three);
    let sphere = Carried::Sphere { center: O, radius: 5. };
    levels("level-multiple", sphere, O, X, Y, &[[3.,0.,0.],[5.,0.,0.],[7.,0.,0.],[0.,0.,2.]]);
    levels("level-far-sphere", Carried::Sphere { center: [0.,0.,2e6], radius: 5. }, O, X, Y, &three);
    levels("level-empty", sphere, O, X, Y, &[]);
    levels("level-no-plane", sphere, O, X, X, &three);
    let cone = Carried::Cone { apex: O, axis: Z, half_angle: std::f64::consts::FRAC_PI_4 };
    levels("level-cone", cone, O, X, Y, &three);
    levels("level-cone-linear", cone, O, [1.,0.,-1.], Y, &three);
    levels("level-envelope", Carried::Torus { center: [0.,0.,2.], major: 6., minor: 1. }, Z, X, Y, &[]);
    let torus = Carried::TorusAbout { center: O, axis: Z, major: 20., minor: 6. };
    levels("level-torus-pair", torus, O, X, Y, &[[20.,0.,0.],[20.,7.,0.]]);
    levels("level-torus-hole", torus, O, X, Y, &[O]);
    levels("level-torus-four", torus, O, Y, Z, &[[0.,0.,3.]]);
    levels("level-torus-tangent", torus, O, Y, Z, &[[0.,0.,6.]]);
    levels("level-torus-reversed", torus, O, Z, Y, &[[20.,0.,3.]]);
}

fn measure(key: &str, items: &[([f64; 3], [f64; 3])]) {
    let Ok(result) = spacing(items) else {
        emit(key, [-1.]);
        return;
    };
    let pattern = match result.pattern { Pattern::Line => 0., Pattern::Circle => 1., Pattern::None => 2. };
    let present = |value: Option<f64>| value.map_or([0.,0.], |v| [1.,v]);
    let count = result.gaps.len();
    let mut values = vec![pattern, result.span, if result.even { 1. } else { 0. }];
    values.extend(present(result.pitch));
    values.push(result.order.len() as f64);
    values.extend(result.order.into_iter().map(|i| i as f64));
    values.push(count as f64);
    for (length, pair) in result.gaps.into_iter().zip(result.gap_points) {
        values.push(length);
        values.extend(pair.into_iter().flatten());
    }
    values.push(result.odd_gaps.len() as f64);
    values.extend(result.odd_gaps.into_iter().map(|i| i as f64));
    if let Some(circle) = result.circle {
        values.extend([1., circle.diameter]);
        values.extend(circle.centre);
        values.extend(present(circle.angle_pitch_deg));
        values.extend(circle.angles_deg);
    } else {
        values.push(0.);
    }
    emit(key, values);
}

fn spacing_cases() {
    let row = (0..5).map(|i| ([22.5 + 88.75 * f64::from(i),20.,f64::from(i % 2)], Z)).collect::<Vec<_>>();
    measure("space-row", &row);
    let line = |x| ([x,0.,0.], Z);
    measure("space-odd", &[0.,88.75,266.25,355.].map(line));
    measure("space-no-pitch", &[0.,10.,25.,45.].map(line));
    measure("space-pitch-tie", &[0.,10.,30.,40.,60.].map(line));
    measure("space-shuffled", &[2.,3.,0.,1.].map(|t| ([3.*t,4.*t,7.], [0.,0.,-2.])));
    let circle = |degree: f64, radius: f64, [cx,cy,cz]: [f64; 3]| {
        let (sin,cos) = degree.to_radians().sin_cos();
        ([cx+radius*cos, cy+radius*sin,cz], Z)
    };
    measure("space-circle", &[15.,195.,75.,315.,135.,255.].map(|a| circle(a,40.,[10.,-5.,3.])));
    measure("space-part-circle", &[0.,60.,120.,180.].map(|a| circle(a,40.,O)));
    let far = 1e9;
    measure("space-large-circle", &[[far,far,0.],[-far,far,0.],[-far,-far,0.],[far,-far,0.]].map(|p| (p,Z)));
    measure("space-large-row", &[0.,1.,2e6].map(line));
    measure("space-short-axis", &[(O,[0.,0.,5e-13]),line(5.),line(10.)]);
    measure("space-no-pattern", &[O,[10.,0.,0.],[10.,10.,0.],[3.,4.,0.]].map(|p| (p,Z)));
    measure("space-opposite-axis", &[(O,Z),([5.,0.,4.],[0.,0.,-1.])]);
    measure("space-shared", &[(O,Z),line(5.),([5.,0.,9.],Z)]);
    measure("space-near-duplicate", &[0.,0.00001,100.].map(line));
    measure("space-skew", &[(O,Z),line(5.),([9.,0.,0.],X)]);
    measure("space-zero-axis", &[(O,O),line(5.)]);
    measure("space-nonfinite", &[(O,Z),([f64::NAN,0.,0.],Z)]);
    measure("space-outside", &[(O,Z),line(1.00001e9)]);
    measure("space-single", &[(O,Z)]);
    measure("space-over-limit", &[(O,Z);65]);
}

fn main() {
    level_cases();
    spacing_cases();
}
