// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the pinned master spline placement, replacement, and assembly queries.

use std::f64::consts::TAU;

use solidcore::error::teeth::{TeethFailure, Why};
use solidcore::teeth::{
    Outline, Piece, Role,
    involute::{External, Fit, spline_pair},
    master_spline::{Circle, Form, Placement, Span, master_pair, master_spline, placement, replaced_period, turned},
    mesh::Material,
    pair::{Motion, Pair, Part},
};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn placement_values(p: Placement) -> [f64; 3] { [f64::from(p.tooth), p.middle, p.turn] }

fn arc_values(arc: Span) -> [f64; 3] { [arc.radius, arc.start, arc.end] }

fn role_value(role: Role) -> f64 {
    match role { Role::Flank => 0., Role::Tip => 1., Role::Root => 2., Role::Fillet => 3. }
}

fn circle_values(outline: &Outline, arc: Span) -> [f64; 9] {
    let (low, high) = outline.radii();
    let mut sum = 0.;
    let mut count = 0;
    let mut long = (0., -1.);
    for piece in outline.tooth() {
        if let Piece::Arc { centre, radius, sweep, role, .. } = piece {
            if *centre == [0., 0.] && (*radius - arc.radius).abs() < 1e-9 {
                sum += sweep;
                count += 1;
                if *sweep > long.0 { long = (*sweep, role_value(*role)); }
            }
        }
    }
    [f64::from(outline.teeth()), outline.tooth().len() as f64, outline.tolerance(), low, high, f64::from(count), sum, long.0, long.1]
}

fn pair_values(pair: &Pair, shaft: Span, hub: Span) -> impl Iterator<Item = f64> {
    let Motion::Turning { ratio } = pair.motion;
    [pair.cycle, ratio, pair.second_start, pair.first.axis[0], pair.first.axis[1], pair.second.axis[0], pair.second.axis[1]]
        .into_iter().chain(arc_values(shaft)).chain(arc_values(hub))
        .chain(circle_values(&pair.first.outline, shaft)).chain(circle_values(&pair.second.outline, hub))
}

fn involute(teeth: u32) -> Pair {
    let shaft = External { module: 1.5, teeth, pressure_angle: 30., addendum: 0.5, dedendum: 0.85,
        shift: 0., tool_tip_radius: 0.4, thinning: 0. };
    let fit = Fit { side_clearance: 0.06, hub_addendum: 0.5, tip_clearance: 0.2, hub_fillet_radius: 0.3, form_clearance: 0.05 };
    spline_pair(&shaft, &fit, 1.35 * 1.5 / 600.).unwrap()
}

fn curved(teeth: u32, middle: f64, split: bool) -> Outline {
    let pitch = TAU / f64::from(teeth);
    let at = |i| {
        let share = f64::from(i) / 16.;
        let r = 10. + (middle - 10.) * (1. - (2. * share - 1.).abs());
        [r * (share * pitch).cos(), r * (share * pitch).sin()]
    };
    let segment = |start, end| Piece::Curve { points: (start..=end).map(at).collect(), role: Role::Flank };
    let pieces = if split { vec![segment(0, 8), segment(8, 16)] } else { vec![segment(0, 16)] };
    Outline::new(teeth, pieces, 1e-3).unwrap()
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn is_reason<T>(result: solidcore::Result<T>, reason: Why) -> bool {
    result.err().is_some_and(|e| matches!(e.teeth_failure(), Some(TeethFailure::Invalid(found)) if *found == reason))
}

fn main() {
    for (name, form) in [("left-out", Form::ToothLeftOut), ("wide", Form::WideTooth)] {
        row(&format!("{name}-placement"), [(20, -360.), (20, 360.), (20, -135.), (20, 271.3), (20, 9.),
            (20, -9.), (20, 0.), (2, 90.), (2, 0.), (2_000, 183.4)].into_iter()
            .flat_map(|(teeth, angle)| placement_values(placement(teeth, form, angle).unwrap())));
        let plain = involute(20);
        for (i, angle) in [-360., 360., -135., 271.3].into_iter().enumerate() {
            let keyed = master_spline(&plain, form, angle).unwrap();
            row(&format!("{name}-keyed-{i}"), placement_values(keyed.placement).into_iter().chain([keyed.middle])
                .chain(pair_values(&keyed.pair, keyed.shaft_arc, keyed.hub_arc)));
        }
        let pitch = plain.first.outline.pitch_angle();
        let keyed = master_spline(&plain, form, 271.3).unwrap().pair;
        let aligned = keyed.through_a_cycle(6, 2.5).unwrap().least.unwrap().distance;
        let wrong = Pair { second_start: pitch, ..keyed }.gap_at(0., 2.5).unwrap().unwrap().distance;
        let free = Pair { second_start: pitch, ..plain.clone() }.gap_at(0., 2.5).unwrap().unwrap().distance;
        row(&format!("{name}-gaps"), [plain.through_a_cycle(6, 2.5).unwrap().least.unwrap().distance, aligned, wrong, free]);

        let offset = Pair { first: Part { axis: [4., -2.], ..plain.first },
            second: Part { axis: [4., -2.], ..plain.second }, second_start: 0.001, ..plain };
        let (keyed, shaft, hub) = master_pair(&offset, form, 3).unwrap();
        row(&format!("{name}-offset"), pair_values(&keyed, shaft, hub));
    }

    let plain = involute(20);
    let outline = &plain.first.outline;
    for (name, circle) in [("smallest", Circle::Smallest), ("largest", Circle::Largest)] {
        let arc = replaced_period(outline, Material::Inside, circle, 0.).unwrap();
        row(name, arc_values(arc.arc).into_iter().chain(circle_values(&arc.outline, arc.arc)));
    }

    let split = curved(6, 11., true);
    row("arc-roles", [(Material::Inside, Circle::Smallest), (Material::Inside, Circle::Largest),
        (Material::Outside, Circle::Smallest), (Material::Outside, Circle::Largest)].into_iter().map(|(material, circle)| {
            let replaced = replaced_period(&split, material, circle, 0.).unwrap();
            role_value(replaced.outline.tooth().iter().find(|p| matches!(p, Piece::Arc { .. })).unwrap().role())
        }));

    let other_count = Pair { second: involute(19).second, ..plain.clone() };
    let other_axis = Pair { second: Part { axis: [4., -2.], ..plain.second.clone() }, ..plain.clone() };
    let other_side = Pair { second: Part { material: Material::Inside, ..plain.second.clone() }, ..plain.clone() };
    let other_ratio = Pair { motion: Motion::Turning { ratio: -1. }, ..plain.clone() };
    let other_phase = Pair { second_start: f64::NAN, ..plain.clone() };
    let once = replaced_period(outline, Material::Inside, Circle::Smallest, 0.).unwrap();
    row("refusals", [placement(1, Form::WideTooth, 0.).is_err(), placement(2_001, Form::WideTooth, 0.).is_err(),
        is_reason(placement(20, Form::ToothLeftOut, -361.), Why::MasterAngleRange),
        is_reason(placement(20, Form::ToothLeftOut, f64::NAN), Why::MasterAngleRange),
        master_pair(&plain, Form::ToothLeftOut, 20).is_err(),
        is_reason(turned(outline, f64::NAN), Why::AngleNotANumber),
        is_reason(replaced_period(outline, Material::Inside, Circle::Largest, f64::INFINITY), Why::AngleNotANumber),
        replaced_period(&once.outline, Material::Inside, Circle::Smallest, 0.).is_err(),
        is_reason(replaced_period(&curved(6, 11., false), Material::Inside, Circle::Largest, 0.), Why::NoCornerOnLargest),
        is_reason(replaced_period(&curved(6, 9., false), Material::Inside, Circle::Smallest, 0.), Why::NoCornerOnSmallest),
        is_reason(master_pair(&other_count, Form::WideTooth, 0), Why::NotAShaftAndHub),
        is_reason(master_pair(&other_axis, Form::WideTooth, 0), Why::NotAShaftAndHub),
        is_reason(master_pair(&other_side, Form::WideTooth, 0), Why::NotAShaftAndHub),
        is_reason(master_pair(&other_ratio, Form::WideTooth, 0), Why::NotAShaftAndHub),
        is_reason(master_pair(&other_phase, Form::WideTooth, 0), Why::HubStartNotANumber)].map(flag));
}
