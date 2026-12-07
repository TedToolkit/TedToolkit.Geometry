// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Calls the pinned spatial constraint kernels and Ops recipes.

use solidcore::eval::constraint::{Dual, V, circumradius, plane_angle_residual, plane_distance, plane_reversed, size};
use solidcore_ops::constraint::{
    NoCorner, arc_circle_points, circle_points, corner_round, of, plane_normal, plane_point, point_on_curve, same_plane,
};
use solidcore_record::{Plane, Vec2, Vec3};

fn operand(values: [f64; 3], index: usize) -> V<Dual> {
    let [x, y, z] = values;
    V { x: Dual::var(x, 3 * index), y: Dual::var(y, 3 * index + 1), z: Dual::var(z, 3 * index + 2) }
}

fn main() {
    let a = operand([0., 0., 0.], 1);
    let b = operand([2., 0., 0.], 2);
    let p = operand([1., 1., 0.], 0);
    show("line", &point_on_curve(p, &[a, b]));
    show("malformed-operands", &point_on_curve(p, &[a]));
    show("collapsed-line", &point_on_curve(p, &[a, operand([0., 0., 0.], 2)]));
    let translate = |[x, y, z]: [f64; 3]| [x + 1e10, y - 1e10, z + 1e10];
    let translated = point_on_curve(operand(translate([1., 1., 0.]), 0),
        &[operand(translate([0., 0., 0.]), 1), operand(translate([2., 0., 0.]), 2)]);
    let line = point_on_curve(p, &[a, b]);
    assert!(translated.iter().zip(&line).all(|(left, right)| left.v == right.v && left.d == right.d));
    show("translation-invariant-line", &translated);
    let c = operand([0., 2., 0.], 3);
    show("circle", &point_on_curve(operand([2., 2., 0.3], 0), &[a, b, c]));
    show("collinear-circle", &point_on_curve(p, &[a, b, operand([4., 0., 0.], 3)]));
    let n = operand([0., 0., 1.], 4);
    show("plane-distance", &[plane_distance(operand([1., 3., 2.], 0), a, n)]);
    show("plane-angle", &plane_angle_residual(a, operand([1., 0., 1.], 2), n, false, 0.2));
    show("reversed-angle", &plane_angle_residual(a, operand([1., 0., -1.], 2), n, true, 0.2));
    show("right-angle", &plane_angle_residual(a, operand([0., 0., 2.], 2), n, false, std::f64::consts::FRAC_PI_2));
    show("collapsed-angle", &plane_angle_residual(a, operand([0., 0., 0.], 2), n, false, 0.2));

    let offset = [[3., -4., 2.], [5., -4., 2.], [3., -2., 2.]];
    let first = [operand([0., 0., 0.], 0), operand([2., 0., 0.], 1), operand([0., 2., 0.], 2)];
    let second = [operand(offset[0], 3), operand(offset[1], 4), operand(offset[2], 5)];
    show("radius", &[circumradius(first[0], first[1], first[2])]);
    show("equal-radius", &[circumradius(first[0], first[1], first[2]) - circumradius(second[0], second[1], second[2])]);
    show("size-as-weight", &[size(b - a, c - a)]);

    constructions();
}

fn constructions() {
    let frame = Plane {
        origin: Vec3::new(10., -5., 7.),
        x: Vec3::new(0., 0., -1.),
        y: Vec3::X,
    };
    let offset = Vec2::new(1.25, -0.25);
    let center = plane_point(&frame, offset);
    vector_values("plane-point", &[center]);
    vector_values("plane-normal", &[plane_normal(&frame)]);
    vector_values("circle-frame", &circle_points(center, frame.x, frame.y, 2., 0.37));
    vector_values("arc-mapped", &arc_circle_points([1.25, -0.25], [1.75, 0.55], &frame));
    vector_values("arc-collapsed", &arc_circle_points([1.25, -0.25], [1.25, -0.25], &frame));

    let xy = Plane::XY;
    for (key, other) in [
        ("plane-mirror", Plane { origin: Vec3::new(4., 6., 0.), y: Vec3::new(0., -1., 0.), ..xy }),
        ("plane-within", Plane { origin: Vec3::new(0., 0., 0.5e-6), ..xy }),
        ("plane-height-boundary", Plane { origin: Vec3::new(0., 0., 1e-6), ..xy }),
        ("plane-separated", Plane { origin: Vec3::new(0., 0., 2e-6), ..xy }),
        ("plane-tilt-within", Plane { y: Vec3::new(0., 1., 5e-10), ..xy }),
        ("plane-tilt-boundary", Plane { y: Vec3::new(0., 1., 1e-9), ..xy }),
        ("plane-tilt-outside", Plane { y: Vec3::new(0., 1., 2e-9), ..xy }),
    ] {
        construction(key, [f64::from(same_plane(&xy, &other))]);
    }
    for (key, end) in [
        ("reversed-true", Vec3::new(0., 0., -2e-9)),
        ("reversed-small", Vec3::new(0., 0., -0.5e-9)),
        ("reversed-boundary", Vec3::new(0., 0., -1e-9)),
        ("reversed-long", Vec3::new(1e8, 0., -0.5)),
        ("reversed-long-flat", Vec3::new(1e8, 0., -0.05)),
    ] {
        construction(key, [f64::from(plane_reversed(of(Vec3::ZERO), of(end), of(Vec3::Z)))]);
    }

    let start = Vec3::new(2., -1., 4.);
    for (key, a, b, c, radius) in [
        ("corner-spatial", start, Vec3::new(2., 2., 4.), Vec3::new(2., -1., 8.), 0.5),
        ("corner-acute", Vec3::ZERO, Vec3::new(4., 0., 0.), Vec3::new(2., 2., 0.), 0.3),
        ("corner-straight", Vec3::ZERO, Vec3::X, Vec3::new(-1., 0., 0.), 0.5),
        ("corner-overlapping", Vec3::ZERO, Vec3::X, Vec3::new(2., 5e-7, 0.), 0.5),
        ("corner-narrow", Vec3::ZERO, Vec3::X, Vec3::new(1., 2e-6, 0.), 0.5),
        ("corner-short", Vec3::ZERO, Vec3::new(1e-12, 0., 0.), Vec3::Y, 0.5),
        ("corner-invalid-radius", Vec3::ZERO, Vec3::X, Vec3::Y, 0.),
        ("corner-nonfinite-radius", Vec3::ZERO, Vec3::X, Vec3::Y, f64::NAN),
        ("corner-overflow", Vec3::ZERO, Vec3::X, Vec3::Y, f64::MAX),
    ] {
        match corner_round(a, b, c, radius) {
            Ok((points, setback)) => construction(key, [0., setback].into_iter()
                .chain(points.iter().flat_map(|p| [p.x, p.y, p.z]))),
            Err(reason) => construction(key, [match reason {
                NoCorner::NoLength => 1.,
                NoCorner::Straight => 2.,
                NoCorner::Overlapping => 3.,
                NoCorner::OutOfRange => 4.,
            }]),
        }
    }
}

fn vector_values(key: &str, values: &[Vec3]) {
    construction(key, values.iter().flat_map(|p| [p.x, p.y, p.z]));
}

fn construction(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("construction\t{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn show(key: &str, rows: &[Dual]) {
    for (i, row) in rows.iter().enumerate() {
        print!("{key}\t{i}\t{:.17e}", row.v);
        for value in row.d {
            print!("\t{value:.17e}");
        }
        println!();
    }
}
