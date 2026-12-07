// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses native involute measurements and the upper flank of the native generated outline.

use solidcore::error::teeth::{TeethFailure, Why};
use solidcore::math::det;
use solidcore::teeth::{Outline, Piece, Point, Role, involute::{self, External, Internal}};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn upper_flank(outline: &Outline) -> &[Point] {
    outline.tooth().iter().find_map(|piece| match piece {
        Piece::Curve { points, role: Role::Flank } if points.iter().all(|point| point[1] >= 0.) => Some(points.as_slice()),
        _ => None,
    }).unwrap()
}

fn rack(key: &str, shaft: External) {
    let outline = shaft.outline(1.0e-3).unwrap();
    let r = shaft.pitch_radius().unwrap();
    let rb = shaft.base_radius().unwrap();
    let thickness = shaft.tooth_thickness().unwrap();
    let (sine, cosine) = det::sin_cos(shaft.pressure_angle.to_radians());
    row(key, [r, thickness, sine, cosine].into_iter().chain(upper_flank(&outline).iter().flat_map(|&[x, y]| {
        let height = -r * sine * sine + sine * (x * x + y * y - rb * rb).max(0.).sqrt();
        [height, x, y]
    })));
}

fn hub(key: &str, hub: Internal) {
    let outline = hub.outline(1.0e-3).unwrap();
    let rb = hub.base_radius().unwrap();
    let tip_half_angle = outline.tooth().iter().find_map(|piece| match piece {
        Piece::Arc { start, role: Role::Tip, .. } => Some(*start),
        _ => None,
    }).unwrap();
    let center = outline.tooth().iter().find_map(|piece| match piece {
        Piece::Arc { centre, role: Role::Fillet, .. } if centre[1] >= 0. =>
            Some((det::hypot(centre[0], centre[1]), det::atan2(centre[1], centre[0]))),
        _ => None,
    }).unwrap_or_else(|| outline.tooth().iter().find_map(|piece| match piece {
        Piece::Arc { radius, sweep, role: Role::Root, .. } => Some((*radius, *sweep / 2.)),
        _ => None,
    }).unwrap());
    row(key, [hub.pitch_radius().unwrap(), rb, hub.form_radius().unwrap(), tip_half_angle, center.0, center.1].into_iter()
        .chain(upper_flank(&outline).iter().flat_map(|&[x, y]| [(x * x + y * y - rb * rb).max(0.).sqrt(), x, y])));
}

fn refusal(hub: Internal) -> f64 {
    let error = hub.pitch_radius().unwrap_err();
    match error.teeth_failure().unwrap() {
        TeethFailure::OutOfRange { what, .. } => match *what {
            "module" => 1., "teeth" => 2., "pressure angle" => 3., "space width" => 4.,
            "minor radius" => 5., "major radius" => 6., "fillet radius" => 7., _ => panic!("{error}"),
        },
        TeethFailure::Invalid(why) => match why {
            Why::SpacesAsWideAsPitch => 8., Why::TipsBelowBase => 9., Why::RootsInsideRound => 10.,
            Why::SpacesMeetAtTips => 11., Why::RootRoundsOverlap => 12., _ => panic!("{error}"),
        },
        _ => panic!("{error}"),
    }
}

fn main() {
    row("function", [-0.7, 0., 0.125, 20_f64.to_radians(), 50_f64.to_radians()].map(involute::inv));
    let shaft = External { module: 2., teeth: 20, pressure_angle: 20., addendum: 1., dedendum: 1.25, shift: 0.,
        tool_tip_radius: 0.3, thinning: 0. };
    rack("rack-standard", shaft);
    rack("rack-undercut", External { module: 3., teeth: 7, ..shaft });
    rack("rack-shifted", External { module: 2.5, teeth: 17, shift: 0.1, thinning: 0.12, ..shaft });

    let profile = Internal { module: 1.5, teeth: 20, pressure_angle: 30., space_width: 2.35, minor_radius: 14.,
        major_radius: 15.9, fillet_radius: 0.15 };
    let base = profile.base_radius().unwrap();
    hub("hub-rounded", profile);
    hub("hub-sharp", Internal { fillet_radius: 0., ..profile });
    hub("hub-cusp", Internal { minor_radius: base, ..profile });
    row("hub-refusals", [
        Internal { module: f64::NAN, ..profile }, Internal { teeth: 2, ..profile }, Internal { pressure_angle: 1., ..profile },
        Internal { space_width: 0., ..profile }, Internal { minor_radius: f64::INFINITY, ..profile },
        Internal { major_radius: 0., ..profile }, Internal { fillet_radius: -0.1, ..profile },
        Internal { space_width: 5., ..profile }, Internal { minor_radius: 12., ..profile },
        Internal { major_radius: 14.1, ..profile }, Internal { minor_radius: base, space_width: 4., ..profile },
        Internal { space_width: 0.1, ..profile },
    ].map(refusal));
}
