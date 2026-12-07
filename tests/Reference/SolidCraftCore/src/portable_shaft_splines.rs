// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the pinned Record, Convert and Ops entry points for portable shaft splines.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use solidcore_ops::shaft_spline as ops;
use solidcore_record::{Plane, Vec3, shaft_spline::{EndChamfer, OutlinePiece, SpaceSection, SplineCorner, SplineForm, SplineMake,
    SplineMaster, SplineNumbers, ToothOutline, ToothRole}};

fn record(key: &str, value: serde_json::Value) { println!("record\t{key}\t{value}"); }

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn straight() -> SplineNumbers {
    SplineNumbers { form: SplineForm::Straight, teeth: 6, length: 18., major_diameter: Some(28.), minor_diameter: Some(23.),
        tooth_width: Some(6.), root_round: Some(0.3), tip_corner: SplineCorner::Chamfered, tip_size: Some(0.3),
        side_clearance: Some(0.05), major_clearance: Some(0.3), minor_clearance: Some(0.2), hub_root_round: Some(0.2),
        hub_tip_round: Some(0.3), with_hub: true, with_shaft: false, ..SplineNumbers::default() }
}

fn at(radius: f64, angle: f64) -> [f64; 2] { [radius * angle.cos(), radius * angle.sin()] }

fn main() {
    let input = straight();
    let plan = ops::plan(&input).unwrap();
    record("plain", serde_json::to_value(&plan).unwrap());
    let keyed_input = SplineNumbers { make: SplineMake::Both, hub_diameter: Some(36.), master: SplineMaster::WideTooth,
        master_angle: Some(35.), end_chamfer: Some(0.5), entry_chamfer: Some(0.5), entry_chamfer_distance2: Some(0.25), ..input.clone() };
    let keyed = ops::plan(&keyed_input).unwrap();
    record("keyed", serde_json::to_value(&keyed).unwrap());

    let points = ops::outline_points(&plan.shaft, 0.25).unwrap();
    row("sampled", [points.len() as f64].into_iter().chain(points.iter().copied().flatten()));
    let loop_ = ops::outline_loop(&plan.shaft, -0.3).unwrap();
    record("loop", serde_json::to_value(&loop_).unwrap());
    row("numbered-tops", loop_.pieces.iter().filter(|p| p.top).map(|p| f64::from(ops::tooth_at(6, -0.3, p.middle))));
    let space = ops::space_section(&plan.shaft, 0., 14.5).unwrap();
    record("space", serde_json::to_value(&space).unwrap());
    record("cutter", serde_json::to_value(ops::cutter_section(&space, 11.5, 5., 14.5).unwrap().unwrap()).unwrap());
    record("region", serde_json::to_value(ops::space_region(&space, 14.5).unwrap()).unwrap());

    let after = at(10., FRAC_PI_2 + 0.6);
    let before = at(10., -FRAC_PI_2 - 0.6);
    let wide = SpaceSection { floor: vec![OutlinePiece::Arc { centre: [0., 0.], radius: 10., start: FRAC_PI_2 + 0.6,
        sweep: -(PI + 1.2), role: ToothRole::Root }], start: after, end: before, apart: true, tolerance: 1e-3 };
    row("wide", [flag(ops::cutter_section(&wide, 8., 5., 11.).unwrap().is_none())]);
    record("wide-region", serde_json::to_value(ops::space_region(&wide, 11.).unwrap()).unwrap());

    let control = [[4., 0.], [4., 1.], [1., 4.], [0., 4.]];
    let knots = [0., 0., 0., 0.5, 1., 1., 1.];
    let spans = ops::bezier_pieces(2, &knots, &control).unwrap();
    row("beziers", [spans.len() as f64].into_iter().chain(spans.iter().flat_map(|p| p.iter().copied().flatten())));
    let raised: Vec<[f64; 2]> = (0..=17).map(|i| {
        let x = 10. * f64::from(i) / 17.;
        [x, x * x / 10.]
    }).collect();
    let high = ToothOutline { teeth: 1, pitch_angle: TAU, tolerance: 1e-6, least_radius: 0., most_radius: 20., tooth: vec![
        OutlinePiece::Spline { degree: 17, knots: (0..36).map(|i| flag(i > 17)).collect(), control: raised, role: ToothRole::Flank },
        OutlinePiece::Line { from: [10., 10.], to: [0., 0.], role: ToothRole::Root },
    ] };
    record("high-loop", serde_json::to_value(ops::outline_loop(&high, 0.).unwrap()).unwrap());

    let rounded_size = SplineNumbers { major_diameter: Some(27.99), ..input.clone() };
    let fitted = ops::fit_to_shaft_within(&rounded_size, 14.);
    row("sized", [fitted.major_diameter.unwrap(), rounded_size.major_diameter.unwrap(), flag(fitted.with_hub), flag(fitted.with_shaft),
        ops::module_for_major_radius(20., 0.5, 0.2, 16.).unwrap(), ops::same_size(14.), ops::tool_margin(2.5),
        ops::cutter_radius(10., 11.5, 14.5, 0.2).unwrap()]);
    row("turning", [ops::copy_turn(0.2, 1.1, true), flag(ops::turn_tells_sense(0., PI)),
        flag(ops::turn_tells_sense(0., FRAC_PI_2)), ops::quarter_turn_in(-1., true)]);

    let chamfer = EndChamfer { radius: 10., radial: 1., axial: 0.8, past: 0.2, flush: Some(9.5) };
    record("chamfer", serde_json::to_value(ops::chamfer_section(&chamfer, 0.1, true).unwrap()).unwrap());
    let raw_plane = Plane { origin: Vec3::new(1., 2., 3.), x: Vec3::new(0., 2., 0.), y: Vec3::new(0., 0., 3.) };
    record("chamfer-plane", serde_json::to_value(ops::chamfer_plane(&raw_plane, -1.0, 0.35)).unwrap());

    record("refused-width", serde_json::to_value(ops::plan(&SplineNumbers { tooth_width: Some(f64::NAN), ..input.clone() }).unwrap_err()).unwrap());
    record("refused-chamfer-shape", serde_json::to_value(ops::plan(&SplineNumbers { end_chamfer_angle: Some(35.), ..input }).unwrap_err()).unwrap());
    record("refused-radius", serde_json::to_value(ops::space_section(&plan.shaft, 0., 13.).unwrap_err()).unwrap());
    record("refused-cutter", serde_json::to_value(ops::cutter_radius(1., 11.5, 14.0, 0.1).unwrap_err()).unwrap());
    record("refused-spline", serde_json::to_value(ops::bezier_pieces(3, &[], &[]).unwrap_err()).unwrap());
    record("refused-arc", serde_json::to_value(ops::chamfer_section(&EndChamfer { radial: 12., flush: None, ..chamfer }, 0.1, true).unwrap_err()).unwrap());
}
