// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::geom::scan_frame;
use solidcore::Vec3;
use solidcore_ops::scan_align::{self, DirectionInput, Frame3D, PlaneInput, ScanAlignment};

const TOL: f64 = 1e-6;
const ORIGIN: [f64; 3] = [1., 2., 3.];
const NORMAL: [f64; 3] = [0., 3., 4.];
const DIRECTION: [f64; 3] = [3., 2., 1.];
const RAW: [f64; 3] = [4., -5., 7.];
const SAMPLES: [[f64; 3]; 8] = [
    [-10., -10., 0.1], [10., -10., -0.1], [10., 10., 0.1], [-10., 10., -0.1],
    [0., 0., -0.5], [0., 0., 0.2], [5., -5., 0.15], [-5., 5., 0.15],
];

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn record_alignment(key: &str, result: ScanAlignment) {
    row(key, result.origin.projected_origin.into_iter()
        .chain([result.origin.off_plane_distance])
        .chain(result.source.x_axis)
        .chain(result.source.y_axis)
        .chain(result.source.z_axis)
        .chain(result.row_major.into_iter().flatten())
        .chain([result.determinant, result.orthogonality_error]));
}

fn main() {
    let fit = scan_align::fit_plane(&SAMPLES, TOL).expect("scattered plane");
    row("noisy-plane", fit.origin.into_iter().chain(fit.normal.map(f64::abs)).chain([
        fit.sample_count as f64, fit.rms_residual, fit.max_abs_residual, if fit.is_planar { 1. } else { 0. },
    ]));
    let primary = PlaneInput::Explicit { origin: ORIGIN, normal: NORMAL };
    let target = scan_align::build_frame([-8., 3., 1.], [2., 0., 1.], [2., 5., 0.], [-8., 3., 1.], false, false, TOL)
        .expect("tilted target").0;
    for (key, flip_normal, flip_direction) in [
        ("upright", false, false), ("flip-normal", true, false),
        ("flip-x", false, true), ("flip-both", true, true),
    ] {
        let result = scan_align::solve_alignment(primary, DirectionInput::Vector(DIRECTION), RAW,
            flip_normal, flip_direction, target, TOL).expect("valid frame alignment");
        record_alignment(key, result);
    }
    let end = [4., 4., 4.];
    let measured = scan_align::solve_alignment(primary, DirectionInput::Points { from: ORIGIN, to: end }, RAW,
        false, false, Frame3D::world(), TOL).expect("in-plane direction between two points");
    let combined = scan_align::compose_column_major(&measured.column_major, &[
        [1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [10., 5., -2., 1.],
    ]);
    row("composed", scan_frame::apply_column_major_point(&combined, Vec3::new(2., 1., 5.)).to_array());
    record_alignment("measured", measured);
    row("refusals", [
        scan_align::fit_plane(&SAMPLES[..2], TOL).is_err(),
        scan_align::fit_plane(&[[1., 0., 0.], [3., 0., 0.], [7., 0., 0.]], TOL).is_err(),
        scan_align::fit_plane(&SAMPLES, 0.).is_err(),
        scan_align::build_frame(ORIGIN, [0.; 3], DIRECTION, RAW, false, false, TOL).is_err(),
        scan_align::build_frame(ORIGIN, NORMAL, NORMAL, RAW, false, false, TOL).is_err(),
        scan_frame::project_direction_onto_plane(Vec3::new(1e-6, 0., 1.), Vec3::Z, TOL).is_err(),
        scan_frame::project_points_direction_onto_plane(Vec3::ZERO, Vec3::new(1e-7, 0., 5.), Vec3::Z, TOL).is_err(),
    ].map(|value| if value { 1. } else { 0. }));
}
