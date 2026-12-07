// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the pinned shaft-spline planner and the section geometry driven by its output.

use solidcore::error::teeth::{PlanRefusal, RequiredUnit, SplineQuantity, TeethFailure, Why};
use solidcore::teeth::{outline::space_section, section::{cutter_section, outline_loop, space_region}, shaft_spline::{
    SplineCorner, SplineForm, SplineMake, SplineMaster, SplineNumbers, SplinePlan,
    cutter_radius, fit_to_shaft_within, module_for_major_radius, plan, same_size, tool_margin,
}};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn involute() -> SplineNumbers {
    SplineNumbers { form: SplineForm::Involute, teeth: 20, length: 20., module: Some(1.5), side_clearance: Some(0.06),
        tip_clearance: Some(0.2), ..SplineNumbers::default() }
}

fn straight() -> SplineNumbers {
    SplineNumbers { form: SplineForm::Straight, teeth: 6, length: 18., major_diameter: Some(28.), minor_diameter: Some(23.),
        tooth_width: Some(6.), root_round: Some(0.3), tip_corner: SplineCorner::Chamfered, tip_size: Some(0.3),
        side_clearance: Some(0.05), major_clearance: Some(0.3), minor_clearance: Some(0.2),
        hub_root_round: Some(0.2), hub_tip_round: Some(0.3), ..SplineNumbers::default() }
}

fn serration() -> SplineNumbers {
    SplineNumbers { form: SplineForm::Serration, teeth: 36, length: 16., major_diameter: Some(20.), minor_diameter: Some(18.8),
        root_round: Some(0.03), tip_corner: SplineCorner::Rounded, tip_size: Some(0.1), side_clearance: Some(0.02),
        major_clearance: Some(0.05), minor_clearance: Some(0.05), hub_root_round: Some(0.03), hub_tip_round: Some(0.05),
        ..SplineNumbers::default() }
}

fn option(v: Option<f64>) -> [f64; 2] { [flag(v.is_some()), v.unwrap_or(0.)] }

fn describe(plan: &SplinePlan) -> impl Iterator<Item = f64> {
    let d = &plan.made;
    [f64::from(d.teeth), d.shaft_major_diameter, d.shaft_minor_diameter, d.hub_major_diameter, d.hub_minor_diameter,
        d.side_clearance_each, d.tip_gap, d.root_gap, d.turning_play, f64::from(d.positions),
        plan.tooth_pitch, plan.tooth_at, plan.shaft_seam, plan.hub_seam, plan.pair.cycle, plan.pair.second_start,
        f64::from(plan.pair.first.outline.teeth()), f64::from(plan.pair.second.outline.teeth()),
        plan.pair.first.outline.tolerance(), plan.pair.second.outline.tolerance()]
        .into_iter().chain(option(d.pitch_diameter)).chain(option(d.base_diameter)).chain(option(d.form_diameter))
        .chain(option(d.undercut.map(flag))).chain(option(d.sharp_tip_diameter)).chain(option(d.form_gap)).chain(option(d.flank_tolerance))
        .chain(option(d.master_tooth.map(f64::from))).chain(option(d.master_turn)).chain(option(plan.master.as_ref().map(|m| m.middle)))
        .chain([plan.end_chamfer, plan.entry_chamfer].into_iter().flat_map(|c| c.map_or([0.; 3], |c| [1., c.axial, c.radial])))
        .chain(plan.hub_arc_on_shaft.map_or([0.; 4], |a| [1., a.radius, a.start, a.end]))
        .chain(plan.spaced_teeth.iter().flat_map(|t| [f64::from(t.tooth), t.angle]))
}

fn tools(plan: &SplinePlan) -> Vec<f64> {
    let shaft = &plan.pair.first.outline;
    let hub = &plan.pair.second.outline;
    let (root, top) = shaft.radii();
    let margin = tool_margin(top - root);
    let reach = top + margin;
    let space = space_section(shaft, plan.tooth_at, reach).unwrap();
    let (after, before) = space.corners;
    let cut = cutter_section(&space.floor, after, before, root, 10., reach, shaft.tolerance()).unwrap().unwrap();
    let radial = space_region(&space.floor, after, before, reach, shaft.tolerance()).unwrap();
    let (sr, st) = shaft.radii();
    let (hr, ht) = hub.radii();
    let shaft_loop = outline_loop(shaft.teeth(), shaft.pitch_angle(), shaft.tooth(), st, 0., shaft.tolerance()).unwrap();
    let hub_loop = outline_loop(hub.teeth(), hub.pitch_angle(), hub.tooth(), ht, 0., hub.tolerance()).unwrap();
    vec![sr, st, hr, ht, margin, cut.middle, cut.axis_at.x, cut.axis_at.y, cut.axis_dir.x, cut.axis_dir.y,
        cut.from[0], cut.from[1], cut.to[0], cut.to[1], flag(cut.spans == radial.spans),
        shaft_loop.pieces.len() as f64, hub_loop.pieces.len() as f64]
}

fn refuses(result: solidcore::Result<SplinePlan>, accept: impl FnOnce(&PlanRefusal) -> bool) -> f64 {
    flag(result.err().is_some_and(|err| matches!(err.teeth_failure(), Some(TeethFailure::Refused(reason)) if accept(reason))))
}

fn main() {
    let inv = involute();
    let str = straight();
    let ser = serration();
    let cases = [
        ("involute", inv.clone()),
        ("involute-keyed", SplineNumbers { make: SplineMake::Both, hub_diameter: Some(40.), master: SplineMaster::ToothOut,
            master_angle: Some(271.3), form_clearance: Some(0.05), hub_root_round: Some(0.3), cutter_diameter: Some(20.),
            end_chamfer: Some(0.4), end_chamfer_angle: Some(32.), entry_chamfer: Some(0.25), entry_chamfer_distance2: Some(0.6),
            ..inv.clone() }),
        ("straight", SplineNumbers { pressure_angle: Some(f64::NAN), module: Some(f64::NAN), ..str.clone() }),
        ("straight-keyed", SplineNumbers { make: SplineMake::Both, hub_diameter: Some(34.), master: SplineMaster::ToothOut,
            end_chamfer: Some(0.5), entry_chamfer: Some(0.), ..str.clone() }),
        ("serration-keyed", SplineNumbers { make: SplineMake::Hub, hub_diameter: Some(27.), master: SplineMaster::WideTooth,
            master_angle: Some(-35.7), entry_chamfer: Some(0.2), entry_chamfer_angle: Some(60.), ..ser.clone() }),
        ("small-keyed", SplineNumbers { teeth: 2, tooth_width: Some(4.), master: SplineMaster::WideTooth, master_angle: Some(90.), ..str.clone() }),
    ];
    for (name, input) in cases {
        let output = plan(&input).unwrap_or_else(|e| panic!("{name}: {e}"));
        row(name, describe(&output));
        if ["involute-keyed", "straight-keyed", "serration-keyed"].contains(&name) {
            row(&format!("{name}-tools"), tools(&output));
        }
    }

    row("sizing", [module_for_major_radius(20., 0.5, 0.2, 16.).unwrap(), flag(module_for_major_radius(0., 0., 0., 10.).is_none()),
        flag(module_for_major_radius(20., 0., 0., f64::INFINITY).is_none()), same_size(0.1), same_size(25.), same_size(f64::NAN),
        tool_margin(-2.), tool_margin(0.02), tool_margin(3.), tool_margin(f64::NAN), cutter_radius(7., 4., 6., 0.25).unwrap()]);
    let missing = SplineNumbers { module: None, profile_shift: Some(0.1), ..inv.clone() };
    let nearly = SplineNumbers { module: Some(1.50001), ..inv.clone() };
    let no_major = SplineNumbers { major_diameter: None, ..str.clone() };
    let close_major = SplineNumbers { major_diameter: Some(27.99), ..str.clone() };
    row("fitted-size", [fit_to_shaft_within(&missing, 15.9).module.unwrap(), fit_to_shaft_within(&nearly, 15.75).module.unwrap(),
        fit_to_shaft_within(&inv, 16.).module.unwrap(), fit_to_shaft_within(&no_major, 14.).major_diameter.unwrap(),
        fit_to_shaft_within(&close_major, 14.).major_diameter.unwrap(), fit_to_shaft_within(&str, 13.).major_diameter.unwrap()]);

    let no_rim = plan(&SplineNumbers { make: SplineMake::Both, hub_diameter: Some(31.), ..str.clone() }).unwrap_err();
    let shallow = plan(&SplineNumbers { cutter_diameter: Some(6.), ..str.clone() }).unwrap_err();
    let limits = match (no_rim.teeth_failure(), shallow.teeth_failure()) {
        (Some(TeethFailure::Refused(PlanRefusal::NoRim { at_least: rim })), Some(TeethFailure::Refused(PlanRefusal::CutterTooSmall { at_least: size }))) => [*rim, *size],
        other => panic!("invalid limit checks: {other:?}"),
    };
    row("thresholds", limits);
    row("input-refusals", [
        refuses(plan(&SplineNumbers { length: f64::NAN, ..inv.clone() }), |r| matches!(r, PlanRefusal::NotANumber { quantity: SplineQuantity::Length })),
        refuses(plan(&SplineNumbers { length: 0., ..inv.clone() }), |r| matches!(r, PlanRefusal::LengthRange { .. })),
        refuses(plan(&SplineNumbers { module: None, ..inv.clone() }), |r| matches!(r, PlanRefusal::Required { quantity: SplineQuantity::Module, unit: RequiredUnit::Mm })),
        refuses(plan(&SplineNumbers { side_clearance: None, ..inv.clone() }), |r| matches!(r, PlanRefusal::Required { quantity: SplineQuantity::SideClearance, unit: RequiredUnit::MmBothSidesOnPitch })),
        refuses(plan(&SplineNumbers { side_clearance: None, ..str.clone() }), |r| matches!(r, PlanRefusal::Required { quantity: SplineQuantity::SideClearance, unit: RequiredUnit::MmEachSideSquareToFlanks })),
        refuses(plan(&SplineNumbers { hub_diameter: Some(40.), ..inv.clone() }), |r| matches!(r, PlanRefusal::HubDiameterWithoutHub)),
        refuses(plan(&SplineNumbers { make: SplineMake::Hub, ..inv.clone() }), |r| matches!(r, PlanRefusal::HubDiameterRequired)),
        refuses(plan(&SplineNumbers { make: SplineMake::Both, hub_diameter: Some(1e6), ..str.clone() }), |r| matches!(r, PlanRefusal::HubDiameterTooLarge { .. })),
        refuses(plan(&SplineNumbers { master_angle: Some(0.), ..inv.clone() }), |r| matches!(r, PlanRefusal::MasterAngleWithoutMaster)),
        refuses(plan(&SplineNumbers { master: SplineMaster::WideTooth, master_angle: Some(361.), ..inv.clone() }), |r| matches!(r, PlanRefusal::MasterAngleRange { .. })),
        refuses(plan(&SplineNumbers { cutter_diameter: Some(1e6), ..str.clone() }), |r| matches!(r, PlanRefusal::CutterNotANumber { .. })),
        refuses(plan(&SplineNumbers { end_chamfer_angle: Some(50.), ..str.clone() }), |r| matches!(r, PlanRefusal::ChamferShapeWithout { quantity: SplineQuantity::EndChamferAngle, .. })),
        refuses(plan(&SplineNumbers { entry_chamfer: Some(0.5), entry_chamfer_angle: Some(40.), entry_chamfer_distance2: Some(0.3), ..str.clone() }), |r| matches!(r, PlanRefusal::ChamferBothShapes { .. })),
        refuses(plan(&SplineNumbers { entry_chamfer: Some(0.5), entry_chamfer_distance2: Some(f64::NAN), ..str.clone() }), |r| matches!(r, PlanRefusal::ChamferDistanceRange { .. })),
        refuses(plan(&SplineNumbers { end_chamfer: Some(0.5), end_chamfer_angle: Some(90.), ..str.clone() }), |r| matches!(r, PlanRefusal::ChamferAngleRange { .. })),
        refuses(plan(&SplineNumbers { end_chamfer: Some(-0.5), ..str.clone() }), |r| matches!(r, PlanRefusal::ChamferRange { .. })),
        refuses(plan(&SplineNumbers { minor_diameter: Some(28.), ..str.clone() }), |r| matches!(r, PlanRefusal::Reason { quantity: Some(SplineQuantity::MinorDiameter), why: Why::MinorNotSmaller })),
        refuses(plan(&SplineNumbers { hub_root_round: Some(1.), ..str.clone() }), |r| matches!(r, PlanRefusal::Reason { quantity: Some(SplineQuantity::HubRootRound), why: Why::HubRootRoundsTooClose })),
        refuses(plan(&SplineNumbers { pressure_angle: Some(65.), ..inv.clone() }), |r| matches!(r, PlanRefusal::Number { quantity: Some(SplineQuantity::PressureAngle), .. })),
        refuses(plan(&SplineNumbers { tip_size: None, ..str.clone() }), |r| matches!(r, PlanRefusal::Required { quantity: SplineQuantity::TipSize, unit: RequiredUnit::MmDownTheFlank })),
    ]);
}
