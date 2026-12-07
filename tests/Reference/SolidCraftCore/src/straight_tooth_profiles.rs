// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes straight tooth profiles and their first turning contacts on the pinned kernel.

use solidcore::error::teeth::{TeethFailure, Why};
use solidcore::teeth::{
    Outline, Piece, Role,
    master_spline::{Form, master_spline},
    pair::Pair,
    straight::{Fit, Serration, StraightSpline, TipCorner, hub_for, serration_hub_for, serration_pair, serration_play, spline_pair, turning_play},
};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn outline_values(outline: &Outline) -> impl Iterator<Item = f64> {
    let (low, high) = outline.radii();
    [f64::from(outline.teeth()), outline.tooth().len() as f64, outline.tolerance(), low, high]
        .into_iter().chain(outline.tooth().iter().flat_map(|piece| {
            let role = match piece.role() { Role::Flank => 0., Role::Tip => 1., Role::Root => 2., Role::Fillet => 3. };
            match *piece {
                Piece::Line { from: [x, y], to: [u, v], .. } => [0., role, x, y, u, v, 0.],
                Piece::Arc { centre: [x, y], radius, start, sweep, .. } => [1., role, x, y, radius, start, sweep],
                _ => panic!("expected an exact line or arc"),
            }
        }))
}

fn straight(tip: TipCorner, root_round: f64) -> StraightSpline {
    StraightSpline { teeth: 6, major_diameter: 28., minor_diameter: 23., tooth_width: 6., root_round, tip }
}

fn serration(tip: TipCorner, root_round: f64) -> Serration {
    Serration { teeth: 36, major_diameter: 20., minor_diameter: 18.8, flank_angle: 90., root_round, tip }
}

fn distance(pair: &Pair, angle: f64, reach: f64) -> f64 {
    Pair { second_start: angle, ..pair.clone() }.gap_at(0., reach).unwrap().unwrap().distance
}

fn play_values(pair: &Pair, play: f64) -> [f64; 5] {
    [play, distance(pair, 0., 0.5), distance(pair, play, 0.5), distance(pair, -play, 0.5), distance(pair, 1.2 * play, 0.5)]
}

fn keyed_values(plain: &Pair, reach: f64) -> impl Iterator<Item = f64> {
    [Form::ToothLeftOut, Form::WideTooth].into_iter().flat_map(move |form| {
        let keyed = master_spline(plain, form, 271.3).unwrap().pair;
        let pitch = plain.first.outline.pitch_angle();
        [keyed.through_a_cycle(6, reach).unwrap().least.unwrap().distance, distance(&keyed, pitch, reach), distance(plain, pitch, reach)]
    })
}

fn is_reason<T>(result: solidcore::Result<T>, reason: Why) -> bool {
    result.err().is_some_and(|e| matches!(e.teeth_failure(), Some(TeethFailure::Invalid(found)) if *found == reason))
}

fn main() {
    let sharp = straight(TipCorner::Plain, 0.);
    let chamfer = straight(TipCorner::Chamfer { size: 0.3 }, 0.3);
    let round = straight(TipCorner::Round { radius: 0.4 }, 0.3);
    let narrow = StraightSpline { teeth: 10, major_diameter: 52., minor_diameter: 46., tooth_width: 5., root_round: 0.4,
        tip: TipCorner::Chamfer { size: 0.4 } };
    let straight_fit = Fit { side_clearance: 0.05, major_clearance: 0.3, minor_clearance: 0.2, hub_root_round: 0.2, hub_tip_round: 0.3 };
    for (i, shaft) in [sharp, chamfer, round, narrow].into_iter().enumerate() {
        let cut = shaft.outline(1e-3).unwrap();
        let hub = hub_for(&shaft, &straight_fit).unwrap();
        let opening = hub.outline(1e-3).unwrap();
        row(&format!("straight-{i}"), [hub.major_diameter, hub.minor_diameter, hub.space_width].into_iter()
            .chain(outline_values(&cut)).chain(outline_values(&opening)));
    }
    for (i, (shaft, side)) in [(chamfer, 0.05), (chamfer, 0.15), (round, 0.05), (round, 0.15), (sharp, 0.),
        (StraightSpline { teeth: 3, tooth_width: 4., ..chamfer }, 0.05)].into_iter().enumerate() {
        let fit = Fit { side_clearance: side, ..straight_fit };
        let pair = spline_pair(&shaft, &fit, 2e-5).unwrap();
        row(&format!("straight-play-{i}"), play_values(&pair, turning_play(&shaft, &fit).unwrap()));
    }

    let flat = serration(TipCorner::Plain, 0.);
    let rounded = serration(TipCorner::Round { radius: 0.1 }, 0.03);
    let coarse = Serration { teeth: 24, major_diameter: 30., minor_diameter: 28.2, flank_angle: 60., root_round: 0.1,
        tip: TipCorner::Chamfer { size: 0.08 } };
    let serration_fit = Fit { side_clearance: 0.02, major_clearance: 0.05, minor_clearance: 0.05, hub_root_round: 0.03, hub_tip_round: 0.05 };
    for (i, (shaft, root, tip)) in [(flat, 0., 0.), (rounded, 0.03, 0.05), (coarse, 0.05, 0.15)].into_iter().enumerate() {
        let fit = Fit { hub_root_round: root, hub_tip_round: tip, ..serration_fit };
        let cut = shaft.outline(1e-3).unwrap();
        let hub = serration_hub_for(&shaft, &fit).unwrap();
        let opening = hub.outline(1e-3).unwrap();
        row(&format!("serration-{i}"), [shaft.sharp_tip_radius().unwrap(), hub.major_diameter().unwrap(), hub.minor_diameter().unwrap()]
            .into_iter().chain(outline_values(&cut)).chain(outline_values(&opening)));
        let pair = serration_pair(&shaft, &fit, 2e-5).unwrap();
        row(&format!("serration-play-{i}"), play_values(&pair, serration_play(&shaft, &fit).unwrap()));
    }

    row("straight-keyed", keyed_values(&spline_pair(&chamfer, &straight_fit, 2.5 / 600.).unwrap(), 3.));
    row("serration-keyed", keyed_values(&serration_pair(&rounded, &serration_fit, 0.6 / 600.).unwrap(), 1.));
    let full_round = StraightSpline { tip: TipCorner::Round { radius: 1. }, tooth_width: 2., root_round: 0., ..chamfer };
    let no_hub_round = Fit { hub_root_round: 0., hub_tip_round: 0., ..straight_fit };
    row("full-round-keyed", keyed_values(&spline_pair(&full_round, &no_hub_round, 1e-3).unwrap(), 3.));

    let invalid = [
        StraightSpline { teeth: 12, tooth_width: 6.5, ..chamfer }.outline(1e-3).is_err(),
        is_reason(StraightSpline { tooth_width: 24., ..chamfer }.outline(1e-3), Why::FlankMissesCircles),
        is_reason(StraightSpline { tip: TipCorner::Round { radius: 3.5 }, ..chamfer }.outline(1e-3), Why::TipCornersMeet),
        StraightSpline { tip: TipCorner::Chamfer { size: 4. }, ..chamfer }.outline(1e-3).is_err(),
        StraightSpline { root_round: 5., ..chamfer }.outline(1e-3).is_err(),
        is_reason(StraightSpline { minor_diameter: 28., ..chamfer }.outline(1e-3), Why::MinorNotSmaller),
        StraightSpline { teeth: 1, ..chamfer }.outline(1e-3).is_err(),
        is_reason(hub_for(&chamfer, &Fit { hub_root_round: 1., ..straight_fit }), Why::HubRootRoundsTooClose),
        is_reason(hub_for(&chamfer, &Fit { hub_tip_round: 0., ..straight_fit }), Why::HubTipsTooClose),
        is_reason(hub_for(&chamfer, &Fit { minor_clearance: 3., ..straight_fit }), Why::MinorClearanceTooLarge),
        Serration { flank_angle: 150., ..flat }.outline(1e-3).is_err(),
        Serration { teeth: 200, ..flat }.outline(1e-3).is_err(),
        Serration { flank_angle: f64::NAN, ..flat }.outline(1e-3).is_err(),
        hub_for(&chamfer, &Fit { major_clearance: f64::INFINITY, ..straight_fit }).is_err(),
    ];
    assert!(invalid.iter().all(|flag| *flag), "refusal rows: {invalid:?}");
    row("refusals", invalid.map(|flag| if flag { 1. } else { 0. }));
}
