// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Vec3, eval::plan::{EvalCurve, EvalSurface}, geom::form_surface_replace as kernel};
use solidcore_ops::form_surface_replace::{SupportFace, replacement_contacts};
use solidcore_record::{Plane, Vec3 as RecordVec3};

const KNOTS: [f64; 4] = [0., 0., 1., 1.];
const TOLERANCE: f64 = 1e-6;

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn point(x: f64, y: f64, z: f64) -> [f64; 4] { [x, y, z, 1.] }
fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn planar(boundary: Vec<[f64; 4]>) -> SupportFace {
    SupportFace {
        surface: EvalSurface::Plane { origin: RecordVec3::ZERO, du: RecordVec3::X, dv: RecordVec3::Y },
        boundary: Some(boundary),
        linear_loop: true,
        edge_count: 4,
    }
}

fn base() -> SupportFace {
    planar(vec![point(0., 0., 0.), point(1., 0., 0.), point(1., 1., 0.), point(0., 1., 0.)])
}

fn ribbon(levels: &[f64], closed: bool) -> SupportFace {
    let ku = if levels.len() == 2 { KNOTS.to_vec() } else { vec![0., 0., 0.5, 0.5, 1., 1.] };
    let ctrl = [0., 1.].into_iter().flat_map(|y| {
        levels.iter().enumerate().map(move |(i, &z)| {
            let w = 1. + i as f64 * 0.5 + y * 0.25;
            [w * (0.25 + 0.125 * i as f64), w * y, w * z, w]
        })
    }).collect();
    SupportFace {
        surface: EvalSurface::Nurbs {
            degree: [1, 1], knots: [ku, KNOTS.to_vec()], count: [levels.len(), 2],
            ctrl, closed: [closed, false],
        },
        boundary: None, linear_loop: false, edge_count: 4,
    }
}

fn wall_contact(x: f64, z1: f64) -> SupportFace {
    planar(vec![point(x, 0., -1.), point(x, 1., -1.), point(x, 1., z1), point(x, 0., z1)])
}

fn result(skin: Vec<SupportFace>, walls: Option<&[Plane]>, tol: f64, base_face: SupportFace) -> Vec<f64> {
    let Some(result) = replacement_contacts::<()>(0, Plane::XY, walls, 2., tol, [Ok(base_face)].into_iter(),
        skin.into_iter().map(Ok)).unwrap()
    else { return vec![0.] };
    let mut result_row = vec![1., result.len() as f64];
    for (wall, faces) in result {
        result_row.extend([wall as f64, faces.len() as f64]);
        result_row.extend(faces.into_iter().map(|face| face as f64));
    }
    result_row
}

fn main() {
    let plane = kernel::HalfSpace::from_axes(Vec3::ZERO, Vec3::X, Vec3::Y);
    let sloped = ribbon(&[-1., 0.], false);
    let hull = kernel::hull(&sloped.surface, &[]).unwrap();
    let opposite = kernel::HalfSpace { normal: -plane.normal, ..plane };
    emit("support-hulls", [
        kernel::maximum_height(&sloped.surface, &[], plane).unwrap(),
        flag(kernel::inside(&hull, &[plane], 0.)),
        flag(kernel::strictly_inside(&sloped.surface, &hull, &[plane], 1e-9)),
        flag(kernel::coplanar(&hull, plane, 1e-9)),
        flag(!kernel::inside(&hull, &[opposite], 1e-9)),
        flag(kernel::points(&[]).is_none()),
        flag(kernel::points(&[[0., 0., 0., 0.]]).is_none()),
        flag(kernel::points(&[[f64::NAN, 0., 0., 1.]]).is_none()),
        flag(kernel::points(&[[1., 2., 3., 1e-12]]).is_none()),
    ]);

    let r = EvalSurface::Revolved {
        profile: EvalCurve { degree: 1, knots: KNOTS.to_vec(), ctrl: vec![point(3., -1., 2.), [8., -2., 10., 2.]] },
        origin: RecordVec3::new(1., -1., 0.), axis: RecordVec3::Z,
        transform: [[2., 0.5, 0., 4.], [0., 1., -0.25, -2.], [0.75, 0., 1.5, 3.]], swap: false,
    };
    emit("affine-revolution", [
        kernel::maximum_height(&r, &[], plane).unwrap(),
        kernel::maximum_height(&r, &[], opposite).unwrap(),
        kernel::maximum_height(&r, &[], kernel::HalfSpace {
            origin: Vec3::new(2., 0., 0.), normal: Vec3::X
        }).unwrap(),
    ]);

    emit("add-spline", result(vec![ribbon(&[0., 1.], false)], None, TOLERANCE, base()));
    emit("add-wrong-side", result(vec![ribbon(&[0., -1.], false)], None, TOLERANCE, base()));
    emit("add-flat-span", result(vec![ribbon(&[1., 0., 0., 0.], false)], None, TOLERANCE, base()));
    emit("add-fully-above", result(vec![ribbon(&[1., 0., 1., 2.], false)], None, TOLERANCE, base()));
    emit("reject-tolerance", result(vec![], None, 1e-10, base()));
    let walls = [Plane::XY, Plane { origin: RecordVec3::X, ..Plane::YZ }];
    emit("cut-contact", result(vec![wall_contact(1., -0.5), ribbon(&[-1., -0.5], false),
        wall_contact(1., -0.25)], Some(&walls), TOLERANCE, base()));
    emit("cut-no-contact", result(vec![ribbon(&[-1., 0.], false)], Some(&walls), TOLERANCE, base()));
    emit("cut-opening-contact", result(vec![base()], Some(&walls), TOLERANCE, base()));
    emit("cut-double-contact", result(vec![wall_contact(1., -0.5)], Some(&[walls[0], walls[1], walls[1]]),
        TOLERANCE, base()));
    emit("cut-protrudes", result(vec![wall_contact(1.01, -0.5)], Some(&walls), TOLERANCE, base()));
    emit("cut-closed-spline", result(vec![ribbon(&[-1., -0.5], true)], Some(&walls), TOLERANCE, base()));
    let mut too_many_edges = ribbon(&[1., 2.], false);
    too_many_edges.edge_count = 16_385;
    emit("reject-edge-budget", result(vec![too_many_edges], None, TOLERANCE, base()));
}
