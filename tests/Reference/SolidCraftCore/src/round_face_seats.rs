// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the pinned seat geometry and portable shaft-spline operations.

use solidcore::{Vec3 as KernelVec, teeth::seat};
use solidcore_ops::shaft_spline as ops;
use solidcore_record::{Plane, Vec3 as V, shaft_spline::{RoundFace, SeatFrame, SeatRefusal}};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }
fn xyz(point: V) -> [f64; 3] { [point.x, point.y, point.z] }

fn frame(key: &str, result: Result<SeatFrame, SeatRefusal>) {
    match result {
        Ok(seat) => row(key, xyz(seat.plane.origin).into_iter().chain(xyz(seat.plane.x))
            .chain(xyz(seat.plane.y)).chain([seat.inward, seat.room]).chain(xyz(seat.at))),
        Err(reason) => row(key, [match reason {
            SeatRefusal::NoDirection => 1., SeatRefusal::NoPlane => 2., SeatRefusal::NoSize => 3.,
        }]),
    }
}

fn main() {
    let diagonal = 1. / 2_f64.sqrt();
    let all_axes = 1. / 3_f64.sqrt();
    for (key, values) in [
        ("angle-tie-z", [all_axes, -all_axes, -all_axes]),
        ("angle-tie-x", [-diagonal, diagonal, 0.]),
        ("angle-y", [0., -1., 0.]),
        ("angle-zero-axis", [0., 0., 0.]),
    ] {
        let (zero, axis) = seat::angle_zero(KernelVec::from_array(values)).unwrap();
        row(key, zero.to_array().into_iter().chain(axis.to_array()));
    }

    let face = RoundFace { axis_point: V::new(1., -3., 4.), axis: V::new(0., 0., -1.), radius: 5., start: -3., end: 7. };
    let pick = V::new(7., 5., -2.);
    let near_start = V::new(1., -3., 7.);
    row("radial-and-ends", [ops::off_cylinder(&face, V::new(7., 5., 900.)),
        ops::off_cylinder(&face, near_start), flag(ops::nearer_start(&face, pick)),
        flag(ops::nearer_start(&face, V::new(1., -3., 2.))), flag(ops::nearer_start(&face, near_start))]);
    frame("seat-near-pick", ops::seat_frame(&face, pick, None));
    frame("seat-explicit-start", ops::seat_frame(&face, pick, Some(near_start)));
    frame("seat-on-axis", ops::seat_frame(&face, near_start, None));

    let oblique = RoundFace { axis: V::new(-diagonal, 0., -diagonal), ..face };
    frame("seat-oblique", ops::seat_frame(&oblique, pick, None));
    for (key, invalid) in [
        ("seat-no-direction", RoundFace { axis: V::new(f64::NAN, 0., 0.), ..face }),
        ("seat-no-plane", RoundFace { axis: V::new(0., 0., 0.), ..face }),
        ("seat-nonfinite-origin", RoundFace { axis_point: V::new(0., f64::INFINITY, 0.), ..face }),
        ("seat-no-radius", RoundFace { radius: 0., ..face }),
        ("seat-reversed-stations", RoundFace { start: face.end, end: face.start, ..face }),
    ] {
        frame(key, ops::seat_frame(&invalid, pick, None));
    }
    let no_axis = RoundFace { axis: V::new(f64::NAN, 0., 0.), ..face };
    row("candidates-no-direction", [flag(ops::start_candidates(&no_axis, pick, false).is_some())]);
    row("shaft-candidates", ops::start_candidates(&face, pick, false).unwrap().into_iter().flat_map(xyz));
    row("bore-candidates", ops::start_candidates(&face, near_start, true).unwrap().into_iter().flat_map(xyz));

    let plane = Plane { origin: V::new(2., 3., 4.), x: V::new(0., 1., 0.), y: V::new(0., 0., 1.) };
    row("normal", seat::normal(&solidcore_convert::plane(&plane)).to_array());
    row("move-radially", xyz(ops::moved_out(&plane, V::new(9., 6., 8.), -2.)).into_iter()
        .chain(xyz(ops::moved_out(&plane, V::new(9., 3., 4.), 8.))));
    let affine = Plane { x: V::new(0., 2., 0.), y: V::new(0., 1., 3.), ..plane };
    row("frame-map", ops::into_frame(&affine).unwrap().into_iter().flatten());
    let singular = Plane { y: V::new(0., 2., 0.), ..plane };
    let nonfinite = Plane { origin: V::new(f64::INFINITY, 3., 4.), ..plane };
    row("frame-refusals", [flag(ops::into_frame(&singular).is_some()), flag(ops::into_frame(&nonfinite).is_some())]);

    let line = ops::axis_gap(V::new(2., 3., 4.), V::new(0., 0., 1.), V::new(5., 7., 1.0e9), V::new(1., 0., 0.));
    let degenerate = ops::axis_gap(V::new(2., 3., 4.), V::new(0., 0., 0.), V::new(5., 7., 16.), V::new(1., 0., 0.));
    let chord = ops::chord_gap(V::new(0., 0., 1.), V::new(2., 3., 4.), V::new(5., 7., 16.));
    row("gaps", [line.lean, line.off, degenerate.lean, degenerate.off, chord.length, chord.lean,
        ops::points_apart([1., -3.], [5., 0.])]);
    let distant = V::new(9., 1.0e200, 4.);
    let large_chord = ops::chord_gap(V::Z, V::new(0., 0., 0.), distant);
    let tiny_chord = ops::chord_gap(V::Z, V::new(0., 0., 0.), V::new(1.0e-200, 0., 0.));
    row("length-limits", [flag(ops::off_cylinder(&face, distant).is_infinite()), flag(large_chord.length.is_infinite()),
        flag(large_chord.lean.is_infinite()), tiny_chord.length, tiny_chord.lean,
        ops::moved_out(&plane, distant, 1.0e200).y / distant.y]);

    let lo = V::new(1., 9., -2.);
    let hi = V::new(5., 13., 2.);
    let angle = std::f64::consts::FRAC_PI_4;
    row("angular-placement", [ops::centre_angle(&plane, lo, hi), flag(ops::lies_turned_back(&plane, lo, hi, 0., angle)),
        flag(ops::lies_turned_back(&plane, lo, hi, 0., -angle)),
        flag(ops::lies_turned_back(&plane, V::new(2., 4., 4.), V::new(2., 4., 4.), 0., angle)),
        ops::copy_turn(-3., 3., false), ops::copy_turn(-3., 3., true),
        ops::quarter_turn_in(-1., false), ops::quarter_turn_in(-1., true)]);
    row("turn-threshold", [0.0009, 0.0011, std::f64::consts::PI, angle, f64::NAN]
        .map(|turn| flag(ops::turn_tells_sense(0., turn))));
    let indeterminate = V::new(f64::NAN, -3., -4.);
    row("inward", [flag(ops::lies_inward(&plane, 1., lo, hi)), flag(ops::lies_inward(&plane, -1., lo, hi)),
        flag(ops::lies_inward(&plane, 1., V::new(1., 0., 0.), V::new(3., 8., 9.))),
        flag(ops::lies_inward(&plane, 1., indeterminate, indeterminate)),
        flag(ops::lies_inward(&plane, -1., indeterminate, V::new(5., 13., 2.)))]);
}
