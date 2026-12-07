// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the pinned external rack cut, fillet separation, and hub fit entry points.

use solidcore::{SolidError, error::teeth::{TeethFailure, Why}, teeth::{Outline, Piece, involute::{External, Fit, Internal, hub_for, spline_pair}, mesh::Material}};

fn row(key: &str, observations: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in observations {
        print!("\t{value:.17e}");
    }
    println!();
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn shaft(module: f64, teeth: u32, shift: f64) -> External {
    External { module, teeth, pressure_angle: 20., addendum: 1., dedendum: 1.25, shift, tool_tip_radius: 0.3, thinning: 0. }
}

fn spline_shaft() -> External {
    External { pressure_angle: 30., addendum: 0.5, dedendum: 0.85, tool_tip_radius: 0.4, ..shaft(1.5, 20, 0.) }
}

fn fit() -> Fit {
    Fit { side_clearance: 0.06, hub_addendum: 0.5, tip_clearance: 0.2, hub_fillet_radius: 0.3, form_clearance: 0.05 }
}

fn outline_values(outline: &Outline) -> Vec<f64> {
    let points = outline.points();
    let (lo, hi) = outline.radii();
    let per_tooth = points.len() / outline.teeth() as usize;
    let mut values = vec![outline.teeth() as f64, outline.tooth().len() as f64, per_tooth as f64, points.len() as f64, lo, hi];
    values.extend(points[0]);
    values.extend(points[per_tooth / 2]);
    values.extend(points[per_tooth - 1]);
    values.extend(points[points.len() - 1]);
    for piece in outline.tooth() {
        values.push(piece.role() as u8 as f64);
        values.extend(piece.start().unwrap());
        values.extend(piece.end().unwrap());
        match piece {
            Piece::Curve { points, .. } => {
                values.push(points.len() as f64);
                values.extend(points[points.len() / 2]);
            }
            Piece::Arc { radius, start, sweep, .. } => values.extend([*radius, *start, *sweep]),
            _ => panic!("unexpected outline piece {piece:?}"),
        }
    }
    values
}

fn describe(key: &str, shaft: External) {
    let pitch = shaft.pitch_radius().unwrap();
    let form = shaft.form_radius().unwrap();
    let tip = shaft.tip_radius().unwrap();
    let outline = shaft.outline(1.0e-3).unwrap();
    row(key, [pitch, shaft.base_radius().unwrap(), shaft.root_radius().unwrap(), tip, form, shaft.tooth_thickness().unwrap(),
        flag(shaft.is_undercut().unwrap()), shaft.half_angle_at(form).unwrap(), shaft.half_angle_at((form + tip) / 2.).unwrap(),
        shaft.half_angle_at(tip).unwrap(), flag(shaft.half_angle_at(form / 2.).is_err())].into_iter().chain(outline_values(&outline)));
}

fn shaft_refusal(shaft: External) -> f64 {
    let error = match shaft.pitch_radius() { Ok(_) => return 0., Err(error) => error };
    match error.teeth_failure().unwrap() {
        TeethFailure::OutOfRange { what, .. } => match *what {
            "module" => 1., "teeth" => 2., "pressure angle" => 3., "addendum" => 4., "dedendum" => 5., "profile shift" => 6.,
            "tool tip radius" => 7., "thinning" => 8., _ => panic!("{error}"),
        },
        TeethFailure::Invalid(why) => match why {
            Why::ToothThickness => 9., Why::RootAboveTipRound => 10., Why::RootInsideAxis => 11., Why::TipRoundsOverlap => 12.,
            Why::FilletMissesFlank => 13., Why::CutThrough => 14., Why::FilletsCross => 15., Why::NoFlankLeft => 17.,
            Why::PointedBelowTip => 18., _ => panic!("{error}"),
        },
        TeethFailure::NotProved { .. } => 16.,
        _ => panic!("{error}"),
    }
}

fn fit_refusal(result: solidcore::Result<Internal>) -> f64 {
    let error: SolidError = match result { Ok(_) => return 0., Err(error) => error };
    match error.teeth_failure().unwrap() {
        TeethFailure::OutOfRange { what, .. } => match *what {
            "side clearance" => 2., "hub addendum" => 3., "tip clearance" => 4., "form clearance" => 5.,
            "fillet radius" => 7., _ => panic!("{error}"),
        },
        TeethFailure::Invalid(Why::HubReachesFillet) => 6.,
        TeethFailure::Invalid(Why::HubRoundsReachTips) => 8.,
        _ => panic!("{error}"),
    }
}

fn main() {
    let plain = shaft(2., 20, 0.);
    describe("plain", plain);
    describe("undercut", shaft(3., 7, 0.));
    describe("shifted", shaft(3., 10, 0.5));
    describe("thinned", External { thinning: 0.12, ..shaft(2.5, 17, 0.1) });
    describe("sharp", External { tool_tip_radius: 0., ..shaft(2., 30, 0.) });
    describe("sharp-undercut", External { tool_tip_radius: 0., ..shaft(2., 8, 0.) });
    describe("full-round", External { tool_tip_radius: 0.47, ..shaft(2., 24, 0.) });

    row("shaft-refusals", [
        External { module: f64::NAN, ..plain }, External { teeth: 2, ..plain }, External { pressure_angle: 50.1, ..plain },
        External { addendum: 0., ..plain }, External { dedendum: 0., ..plain }, External { shift: -5., ..plain },
        External { tool_tip_radius: -0.1, ..plain }, External { thinning: f64::INFINITY, ..plain },
        External { thinning: 10., ..plain }, External { tool_tip_radius: 1.3, ..plain }, External { teeth: 5, dedendum: 4.9, ..plain },
        External { tool_tip_radius: 0.6, ..plain }, External { addendum: 4., ..plain },
    ].map(shaft_refusal));

    let families = [
        External { pressure_angle: 14.5, tool_tip_radius: 0., ..shaft(2., 6, 0.) },
        External { pressure_angle: 14.5, ..shaft(2., 6, 0.) },
        External { thinning: 0.3, dedendum: 1.6, ..shaft(1.5, 9, 0.) },
        External { pressure_angle: 17.5, tool_tip_radius: 0.1, ..shaft(3., 5, 0.) },
    ];
    let mut through_cases = Vec::new();
    for family in families {
        let at = |shift| shaft_refusal(External { shift, ..family });
        let mut through = 0.;
        for _ in 0..40 {
            through -= 0.05;
            if at(through) == 14. { break; }
        }
        assert_eq!(at(through), 14.);
        let mut standing = through + 0.05;
        for _ in 0..28 {
            let middle = 0.5 * (through + standing);
            if at(middle) == 14. { through = middle; } else { standing = middle; }
        }
        let (kept, lost) = (standing + 0.001, standing - 0.001);
        through_cases.extend([family.module, f64::from(family.teeth), family.pressure_angle, family.dedendum, family.tool_tip_radius,
            family.thinning, kept, lost, at(kept), at(lost)]);
    }
    row("cut-through-limits", through_cases);

    let shaft = spline_shaft();
    let f = fit();
    let hub = hub_for(&shaft, &f).unwrap();
    row("hub-fit", [hub.module, f64::from(hub.teeth), hub.pressure_angle, hub.space_width, hub.minor_radius, hub.major_radius,
        hub.fillet_radius, hub.base_radius().unwrap(), hub.form_radius().unwrap()]);
    let mut pair = spline_pair(&shaft, &f, 1.0e-3).unwrap();
    let (angle, axis) = pair.second_at(0.25);
    let primary_axis = pair.first.axis;
    let material = [flag(pair.first.material == Material::Inside), flag(pair.second.material == Material::Outside)];
    pair.second_start = 0.15;
    let (shifted_angle, _) = pair.second_at(-0.25);
    row("mated-pair", [pair.cycle, angle, shifted_angle, axis[0], axis[1], primary_axis[0], primary_axis[1], material[0], material[1]]);
    row("mated-shaft", outline_values(&pair.first.outline));
    row("mated-hub", outline_values(&pair.second.outline));
    row("fit-refusals", [Fit { side_clearance: -0.1, ..f }, Fit { hub_addendum: 0., ..f }, Fit { tip_clearance: 0., ..f },
        Fit { form_clearance: -0.1, ..f }, Fit { hub_addendum: 2., ..f }, Fit { hub_fillet_radius: -0.1, ..f }]
        .map(|f| fit_refusal(hub_for(&shaft, &f))));
    let mut room_cases = Vec::new();
    for (side, tip) in [(0., 0.05), (0.02, 0.05), (0.06, 0.1)] {
        let settings = |radius| Fit { side_clearance: side, tip_clearance: tip, hub_fillet_radius: radius, ..f };
        let (mut fits, mut reaches) = (0., 1.);
        for _ in 0..45 {
            let middle = 0.5 * (fits + reaches);
            if hub_for(&shaft, &settings(middle)).is_ok() { fits = middle; } else { reaches = middle; }
        }
        room_cases.extend([side, tip, fits - 0.002, fits + 0.002, fit_refusal(hub_for(&shaft, &settings(fits - 0.002))),
            fit_refusal(hub_for(&shaft, &settings(fits + 0.002)))]);
    }
    row("tip-round-limits", room_cases);
}
