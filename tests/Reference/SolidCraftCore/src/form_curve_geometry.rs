// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::{affine, form_curves as form};
use solidcore_record::{Plane, Vec3};

const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn xyz(value: Vec3) -> [f64; 3] { [value.x, value.y, value.z] }
fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }
fn phase(value: form::RimPhase) -> [f64; 2] {
    match value {
        form::RimPhase::Missing => [0., -1.],
        form::RimPhase::Unique(i) => [1., i as f64],
        form::RimPhase::Ambiguous => [2., -1.],
    }
}

fn main() {
    let du = Vec3::new(2., 0., 0.5);
    let dv = Vec3::new(0., 3., 0.5);
    for (id, a, b, dir) in [
        ("selection", du, dv, [1., 0.25]),
        ("selection-scaled", du * 1e-240, dv * 1e240, [1., 0.]),
        ("selection-swapped", dv, du, [0., -1.]),
    ] {
        row(id, form::selection_frame(a, b, dir).expect("regular differential").into_iter().flat_map(xyz));
    }
    let guide = form::guide_frame(du, dv).expect("guide frame");
    let target = form::guide_frame(Y, Z).expect("placed guide frame");
    row("guide", guide.into_iter().flat_map(xyz));
    row("transport", xyz(form::transport_detail(Vec3::new(12., 3., -4.), Vec3::new(1., -5., 2.), guide, target)));
    let (fraction, distance) = form::segment_proximity(Vec3::new(0.4, 2., 0.), O, X).expect("nearest segment point");
    row("stations", [fraction, distance, form::transverse_sine(du, dv).expect("chart angle"),
        form::component_along(du, X), flag(form::stations_agree(O, Vec3::new(1e-6, 0., 0.), 1e-6))]
        .into_iter().chain(xyz(form::winding_normal(O, Z, [O, Y, X + Y, X, O].into_iter())))
        .chain(xyz(form::continued_control(Z, X, X + Y))));
    row("frame-refusals", [
        flag(form::selection_frame(X, X + Y * 1e-10, [1., 0.]).is_none()),
        flag(form::selection_frame(X, Y, [0., 0.]).is_none()),
        flag(form::selection_axes(Z, Z).is_none()),
        flag(form::guide_frame(O, Y).is_none()),
        flag(form::segment_direction(Vec3::new(1e-10, 0., 0.)).is_none()),
        flag(form::segment_proximity(X, O, Vec3::new(1e-12, 0., 0.)).is_none()),
    ]);

    let matrix = affine::translation([4., -2., 3.]).expect("placement");
    let knots = [vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]];
    let net = [[0., 0., 0., 1.], [2., 0., 1., 1.], [0., 3., 0., 1.], [4., 6., 2., 2.]];
    let station = |uv| form::fitted_station([1, 1], &knots, [2, 2], &net, uv, &matrix, |value| *value);
    row("placed", xyz(station([0.37, 0.61]).expect("rational station")).into_iter()
        .chain([flag(station([1.1, 0.5]).is_none()), flag(station([0.4, f64::NAN]).is_none())]));

    let mut planes = [Plane::XY, Plane { origin: Vec3::new(4., 2., 1e-14), ..Plane::XY }];
    let normal = form::coplanar_normal(planes.into_iter()).expect("plane agreement");
    planes[1].origin.z = 1e-8;
    let offset = |symmetric| {
        let (offsets, tolerance) = form::wall_offsets(normal, -4.0, symmetric).expect("wall offsets");
        offsets.into_iter().flat_map(xyz).chain([tolerance])
    };
    row("walls", xyz(normal).into_iter()
        .chain([flag(form::coplanar_normal(planes.into_iter()).is_none())])
        .chain(offset(true)).chain(offset(false))
        .chain([flag(form::wall_offsets(Z, 1e-11, false).is_none())]));

    let q = [[0., 0., 0., 1.], [2., 3., 0., 2.], [4., 0., 0., 1.]];
    let k = [0., 0., 0., 1., 1., 1.];
    let mut work = 9;
    let (trim, rows) = form::swept_controls(2, &k, &q, [0.25, 0.75], [Z, Z * 3.], &mut work).expect("swept trim");
    row("swept-trim", [work as f64].into_iter().chain(trim).chain(rows.into_iter().flatten()));
    let poor = &mut 8;
    row("swept-budget", [flag(form::swept_controls(2, &k, &q, [0.25, 0.75], [Z, Z * 3.], poor).is_none()), *poor as f64]);
    let (positions, weights) = form::rational_controls_in_frame(&q, &matrix).expect("definition controls");
    row("rational-frame", positions.into_iter().flat_map(xyz).chain(weights));

    let rim_a = [[O, X], [X, Y], [Y, O]];
    let rim_b = [[Y, X], [X, O], [O, Y]];
    let repeated = [[O, O]; 3];
    row("rims", phase(form::reversed_rim_phase(&rim_a, &rim_b, 1e-7)).into_iter()
        .chain(phase(form::reversed_rim_phase(&rim_a, &rim_a, 1e-7)))
        .chain(phase(form::reversed_rim_phase(&repeated, &repeated, 1e-7)))
        .chain(form::endpoint_directions([O, O], [O, O], 0.).map(flag)));
    let saved = [O, X, Y, O];
    let current = saved.map(|p| p * 2. + Vec3::new(12., -10., 1.));
    let mut reversed = current;
    reversed.reverse();
    row("ordered-controls", [
        flag(form::controls_follow(&saved, &current)), flag(form::controls_follow(&saved, &reversed)),
        flag(form::continued_control_within_roundoff(X, X + Y * 1e-13, 3)),
        flag(form::continued_control_within_roundoff(X, X + Y * 1e-8, 3)),
    ]);

    let linear_knots = [0., 0., 1., 1.];
    let line = [[0., 0., 0., 1.], [2., 0., 0., 2.]];
    let lobes_knots = [0., 0., 0., 0., 1., 1., 1., 1.];
    let lobes = [[0., 0., 0., 1.], [0., 10., 0., 1.], [1., -10., 0., 1.], [1., 0., 0., 1.]];
    let broken = [0., 0., 0.27, 0.27, 1., 1.];
    let bent = [0., 0., 0.27, 1., 1.];
    let corners = [[0., 0., 0., 1.], [1., 2., 0., 1.], [3., -1., 0., 1.], [4., 0., 0., 1.]];
    row("reverse-line", form::chord_samples(1, &linear_knots, &line, [0.75, 0.25], 0.001, 9)
        .expect("reverse line").into_iter().flat_map(xyz));
    row("lobes", form::chord_samples(3, &lobes_knots, &lobes, [0., 1.], 0.001, 2048)
        .expect("certified lobes").into_iter().flat_map(xyz));
    row("knot-stations", form::chord_samples(1, &bent, &corners[..3], [0., 1.], 0.001, 10)
        .expect("knot stations").into_iter().flat_map(xyz));
    row("sample-refusals", [
        flag(form::chord_samples(3, &lobes_knots, &lobes, [0., 1.], 0.001, 9).is_none()),
        flag(form::chord_samples(1, &broken, &corners, [0., 1.], 0.001, 30).is_none()),
        flag(form::chord_samples(1, &linear_knots, &line, [0., 0.], 0.001, 9).is_none()),
        flag(form::chord_samples(1, &linear_knots, &[[0., 0., 0., 1.], [2., 0., 0., 0.]], [0., 1.], 0.001, 9).is_none()),
    ]);
}
