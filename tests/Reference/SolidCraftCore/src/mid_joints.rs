// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Vec3, kernel::{Kernel, KernelOptions}, surface::{face_pair, mid_joint as kernel}};
use solidcore_ops::{face_pair::OutwardPlane, mid_joint::{self as joint, Ellipse, JointCircle, Line, PlaneCylinder}, mid_sheet::Frame};
use solidcore_record::{Loop2, Region2, Seg2, Vec2, brep::{Brep, Curve, Edge, EdgeUseRef, Frame as RecordFrame}};
use std::f64::consts::TAU;

const O: [f64; 3] = [0.; 3];
const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const Z: [f64; 3] = [0., 0., 1.];

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }
fn v(a: [f64; 3]) -> Vec3 { Vec3::new(a[0], a[1], a[2]) }
fn arr(a: Vec3) -> [f64; 3] { [a.x, a.y, a.z] }
fn plane(point: [f64; 3], outward: [f64; 3]) -> OutwardPlane { OutwardPlane { point, outward } }
fn kplane(point: [f64; 3], outward: [f64; 3]) -> face_pair::OutwardPlane {
    face_pair::OutwardPlane { point: v(point), outward: v(outward) }
}

fn planes_and_movement() {
    let front = plane([5., 1., 3.], Y);
    let side = plane([1., -4., 9.], [2., 0., 0.]);
    let seam = joint::planes_meeting(&front, &side).unwrap().unwrap();
    row("planes", seam.point.into_iter().chain(seam.direction));
    let near = plane([1., 0., 0.], [1., 2f64.powi(-27), 0.]);
    let mut k = Kernel::new(&KernelOptions::default());
    k.tolerances.ang_tol_deg = 0.;
    let line = kernel::planes_meeting(&k, &kplane([1., 0., 0.], X), &kplane(near.point, near.outward)).unwrap().unwrap();
    row("near-parallel", arr(line.point).into_iter().chain(arr(line.direction)).chain([
        flag(joint::planes_meeting(&side, &near).unwrap().is_none()),
    ]));
    let opposite = plane([8., 0., 0.], [-1., 0., 0.]);
    row("plane-refusals", [
        flag(joint::planes_meeting(&side, &opposite).unwrap().is_none()),
        flag(joint::planes_meeting(&side, &plane(O, O)).is_err()),
        flag(joint::planes_meeting(&side, &plane([f64::NAN, 0., 0.], Z)).is_err()),
        flag(joint::planes_meeting(&plane([f64::MAX, f64::MAX, 0.], [1., 1., 0.]), &plane(O, Z)).unwrap().is_none()),
    ]);

    let leg = [[2., 1., 0.], [40., 1., 0.], [40., 1., 20.], [2., 1., 20.]];
    for (key, line) in [
        ("extend-edge", seam),
        ("trim-edge", Line { point: [3., 1., 0.], direction: [0., 0., 8.] }),
    ] {
        row(key, joint::move_edge_onto_line(&leg, 3, &line).unwrap().unwrap().into_iter().flatten());
    }
    let flat = [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [-1., 0., 0.]];
    let collapsed = [leg[0], leg[1], leg[2], leg[0]];
    row("edge-refusals", [
        flag(joint::move_edge_onto_line(&leg, 0, &seam).unwrap().is_none()),
        flag(joint::move_edge_onto_line(&flat, 0, &Line { point: [0., 0.5, 0.], direction: X }).unwrap().is_none()),
        flag(joint::move_edge_onto_line(&leg, 3, &Line { point: [1., 2., 0.], ..seam }).is_err()),
        flag(joint::move_edge_onto_line(&leg, usize::MAX, &seam).is_err()),
        flag(joint::move_edge_onto_line(&collapsed, 3, &seam).is_err()),
        flag(joint::move_edge_onto_line(&leg[..2], 0, &seam).is_err()),
        flag(joint::move_edge_onto_line(&vec![O; 100001], 0, &seam).is_err()),
    ]);
}

fn section(key: &str, on: OutwardPlane, axis_point: [f64; 3], radius: f64) {
    match joint::plane_meets_cylinder(&on, axis_point, Z, radius).unwrap() {
        None => row(key, [0.]),
        Some(PlaneCylinder::Lines(lines)) => row(key, [1., lines.len() as f64].into_iter()
            .chain(lines.into_iter().flat_map(|l| l.point.into_iter().chain(l.direction)))),
        Some(PlaneCylinder::Ellipse { ellipse, square, tilted }) => row(key, [2., flag(square), flag(tilted)].into_iter()
            .chain(ellipse.centre).chain(ellipse.major).chain(ellipse.minor)),
    }
}

fn circle_edges(edges: &[([f64; 3], [f64; 3], usize)]) -> Brep {
    let edges = edges.iter().map(|&(x_axis, y_axis, count)| Edge {
        curve: Curve::Circle { frame: RecordFrame { origin: O, x_axis, y_axis }, radius: 1. },
        nurbs: None, interval: [0., 0.1], vertices: [0, 0], tolerance: 1e-7,
        uses: vec![EdgeUseRef { face: 0, r#loop: 0, position: 0, upper: false }; count],
    }).collect();
    Brep { version: 1, tolerance: 1e-7, regions: vec![], shells: vec![], faces: vec![], edges, vertices: vec![] }
}

fn cylindrical_geometry() {
    let floor = plane([0., 0., 2.], Z);
    section("square-section", floor, [1., -2., -90.], 9.);
    section("skew-section", plane([0., 0., 2.], [1., 0., 2.]), O, 9.);
    section("near-square", plane([0., 0., 2.], [0., 1e-7, 1.]), O, 9.);
    section("near-square-wide", plane([0., 0., 2.], [0., 1e-7, 1.]), O, 900.);
    section("near-axial", plane(O, [1., 0., 1.01e-12]), O, 9.);
    section("axial", plane([3., 0., 0.], X), O, 9.);
    section("tangent", plane([9. + 5e-6, 0., 0.], X), O, 9.);
    section("clear", plane([9. + 2e-5, 0., 0.], X), O, 9.);
    section("huge-circle", floor, O, 1e155);
    section("huge-axial", plane(O, X), O, 1e155);
    row("section-refusals", [
        flag(joint::plane_meets_cylinder(&plane([0., 0., 1.], Z), [0., 0., -1e16], Z, 9.).is_err()),
        flag(joint::plane_meets_cylinder(&floor, O, O, 9.).is_err()),
        flag(joint::plane_meets_cylinder(&floor, O, Z, 0.).is_err()),
        flag(joint::plane_meets_cylinder(&plane(O, [1., 0., 2e-12]), O, Z, 1e308).is_err()),
    ]);

    let axes = Ellipse { centre: [4., -2., 7.], major: [3., 0., 2.], minor: [0., -2., 0.] };
    let xy = Frame { origin: [1., 3., 0.], x: X, y: Y };
    let far = 2f64.powi(54);
    let far_circle = Ellipse { centre: [far, 0., 0.], major: X, minor: Y };
    let far_xy = Frame { origin: far_circle.centre, x: X, y: Y };
    for (key, frame, ellipse) in [("ellipse-quarters", &xy, &axes), ("far-quarters", &far_xy, &far_circle)] {
        row(key, joint::ellipse_in_frame(frame, ellipse).unwrap().into_iter()
            .flat_map(|q| q.a.into_iter().chain(q.apex).chain(q.b).chain([q.w])));
    }
    row("ellipse-refusals", [
        flag(joint::ellipse_in_frame(&xy, &Ellipse { minor: Z, ..axes }).is_err()),
        flag(joint::ellipse_in_frame(&Frame { origin: O, x: X, y: Y }, &far_circle).is_err()),
    ]);

    let high = plane([0., 0., 1e308], Z);
    row("axial-travel", [
        joint::along_axis_to_plane(&floor, [3., 0., -8.], [0., 0., 4.]).unwrap().unwrap(),
        joint::along_axis_to_plane(&floor, [3., 0., -8.], [0., 0., -4.]).unwrap().unwrap(),
        flag(joint::along_axis_to_plane(&floor, O, [1., 0., 0.005]).unwrap().is_none()),
        flag(joint::along_axis_to_plane(&high, [0., 0., -1e308], Z).is_err()),
        joint::along_axis_to_plane(&high, O, Z).unwrap().unwrap(),
    ]);
    let moved = joint::onto_cylinder(O, Z, 10., [3., 4., 2.]).unwrap();
    let moved_far = joint::onto_cylinder([0., 0., 1e20], Z, 10., [3., 4., 2.]).unwrap();
    row("radial-projection", moved.into_iter().chain(moved_far).chain([
        flag(joint::onto_cylinder(O, Z, 10., [0., 0., 2.]).is_err()),
        flag(joint::onto_cylinder(O, Z, -1., [3., 4., 2.]).is_err()),
    ]));

    let ground = plane(O, Z);
    let third = 1. / 3.;
    let tx = [2. * third, third, 2. * third];
    let ty = [-2. * third, 2. * third, third];
    let tilted = circle_edges(&[(tx, ty, 1)]);
    row("rims", [
        flag(joint::rim_on_plane(&circle_edges(&[(X, Y, 1)]), &ground, 0.).unwrap()),
        flag(joint::rim_on_plane(&circle_edges(&[(X, Y, 2)]), &ground, 0.).unwrap()),
        flag(joint::rim_on_plane(&tilted, &ground, 0.72).unwrap()),
        flag(joint::rim_on_plane(&tilted, &ground, 0.75).unwrap()),
        flag(joint::rim_on_plane(&circle_edges(&[(tx, ty, 1), (X, Y, 1)]), &ground, 0.72).unwrap()),
        flag(joint::rim_on_plane(&tilted, &ground, f64::NAN).is_err()),
        kernel::circle_off_plane(&kplane(O, Z), v([5., -3., 0.01]), v(tx), v(ty), 9.).unwrap(),
        flag(kernel::circle_on_plane(&kplane(O, Z), v(O), v(X), v(Y), 0., 0.).unwrap()),
        flag(kernel::circle_off_plane(&kplane(O, Z), v(O), v(X), v(X), 1.).is_err()),
    ]);
}

fn hole(center: Vec2, radius: f64) -> Loop2 {
    Loop2 { segs: vec![Seg2::Arc { center, radius, start: TAU, sweep: -TAU }] }
}

fn disk(c: Vec2, radius: f64, holes: Vec<Loop2>) -> Region2 {
    Region2 { outer: Loop2::circle(c, radius), holes }
}

fn square(half: f64, holes: Vec<Loop2>) -> Region2 {
    let outer = Loop2::polygon(&[Vec2::new(-half, -half), Vec2::new(half, -half),
        Vec2::new(half, half), Vec2::new(-half, half)]);
    Region2 { outer, holes }
}

fn tube(c: Vec2) -> JointCircle { JointCircle { centre: c, radius: 9., inner: 8., outer: 10. } }

fn joined(key: &str, shared: &[Region2], filled: &[Region2], area: f64, circles: &[JointCircle]) {
    let result = joint::join_on_circles(shared, filled, area, circles, 1e-6).unwrap();
    let shapes: Vec<_> = result.shared.iter().map(solidcore_convert::region2).collect();
    let holes = result.shared.iter().map(|r| r.holes.len()).sum::<usize>();
    row(key, [result.shared.len() as f64, holes as f64, kernel::regions_area(&shapes).unwrap(),
        result.filled_over, result.joined.len() as f64, result.partial.len() as f64].into_iter()
        .chain(result.joined.into_iter().chain(result.partial).map(|i| i as f64)));
}

fn circular_joints() {
    let o = Vec2::new(0., 0.);
    let far = Vec2::new(100., 0.);
    let end = Vec2::new(19., 0.);
    let cup = |centre| JointCircle { centre, radius: 19., inner: 18., outer: 20. };
    let other_opening = disk(Vec2::new(20., 0.), 2., vec![]);
    let foot = disk(o, 10., vec![hole(o, 8.)]);
    joined("join-plate", &[square(30., vec![hole(o, 8.)])], &[foot.clone()], 123., &[tube(o)]);
    joined("join-retain-filled", &[square(30., vec![hole(o, 8.)])], &[foot, other_opening], 123., &[tube(o)]);
    joined("join-floor", &[disk(o, 18., vec![hole(Vec2::new(8., 0.), 2.)])], &[], 0., &[cup(o)]);
    joined("join-floors", &[disk(o, 18., vec![]), disk(far, 18., vec![])], &[], 0., &[cup(o), cup(far)]);
    joined("join-partial", &[square(30., vec![hole(end, 8.)])], &[], 5., &[tube(end), tube(far)]);
    joined("join-empty", &[], &[], 5., &[tube(o)]);
    let bad = JointCircle { inner: 12., ..tube(o) };
    row("join-refusals", [flag(joint::join_on_circles(&[square(30., vec![])], &[], 0., &[bad], 1e-6).is_err())]);
    let floor = disk(o, 18., vec![]);
    for (key, radius) in [("joint-on-inner-radius", 18.), ("joint-on-outer-radius", 20.)] {
        match joint::join_on_circles(std::slice::from_ref(&floor), &[], 0., &[JointCircle { radius, ..cup(o) }], 1e-6) {
            Ok(result) => {
                let shapes: Vec<_> = result.shared.iter().map(solidcore_convert::region2).collect();
                row(key, [1., result.joined.len() as f64, kernel::regions_area(&shapes).unwrap()]);
            }
            Err(_) => row(key, [0.]),
        }
    }

    let c = kernel::JointCircle { centre: solidcore::math::Point2::new(0., 0.), radius: 9., inner: 8., outer: 10. };
    let bands = kernel::circle_joint_bands(&c).unwrap();
    let small = kernel::circle_joint_bands(&kernel::JointCircle { inner: 1., radius: 2., outer: 4., ..c }).unwrap();
    row("bands", [&bands.outer_disc, &bands.joint_disc, &bands.inner_disc, &bands.rim, &bands.foot,
        &bands.outside, &bands.inside, &small.inside].into_iter().flat_map(|r| {
        let area = kernel::regions_area(std::slice::from_ref(r)).unwrap();
        let outer = r.outer.signed_area().unwrap().value;
        let inner = r.holes.first().map_or(0., |h| h.signed_area().unwrap().value);
        [area, outer, inner]
    }));
    let short = |d| solidcore_convert::region2(&disk(o, 12. - d, vec![hole(o, 10.)]));
    let sliver = solidcore_convert::region2(&square(0.5e-7, vec![]));
    let coverage = |r, tol| kernel::band_coverage(r, &bands.outside, tol).unwrap() as u8 as f64;
    row("band-coverage", [
        coverage(&[], 1e-6), coverage(std::slice::from_ref(&sliver), 1e-6), coverage(&[short(1.)], 1e-6),
        coverage(&[short(1.7e-6)], 1e-6), coverage(&[short(2e-6)], 1e-6),
        coverage(&[short(1.7e-7)], 1e-7), coverage(&[short(2e-7)], 1e-7),
        kernel::area_left(&[sliver], 1e-6).unwrap(), kernel::area_left(&[bands.outer_disc], 1e-6).unwrap(),
    ]);
}

fn main() {
    planes_and_movement();
    cylindrical_geometry();
    circular_joints();
}
