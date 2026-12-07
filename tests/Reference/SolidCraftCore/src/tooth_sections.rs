// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the pinned profile, cutter and end-chamfer section entry points.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use solidcore::error::teeth::{PlanRefusal, ProfileWhy, TeethFailure, Why};
use solidcore::eval::Frame;
use solidcore::prism::profile::Seg2;
use solidcore::teeth::{Piece, Point, Role, outline::space_section,
    section::{ChamferRefusal, CutterSection, EndChamfer, MOST_SPACE, OutlineLoop, SpaceRegion,
        chamfer_plane, chamfer_section, cutter_section, outline_loop, space_region, tooth_at},
    straight::{StraightSpline, TipCorner}};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn role_value(role: Role) -> f64 {
    match role { Role::Flank => 0., Role::Tip => 1., Role::Root => 2., Role::Fillet => 3. }
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn segment(s: &Seg2) -> Vec<f64> {
    match *s {
        Seg2::Line { a, b } => vec![0., a.x, a.y, b.x, b.y],
        Seg2::Arc { center, radius, start, sweep } => vec![1., center.x, center.y, radius, start, sweep],
        Seg2::Conic { a, apex, b, w } => vec![2., w, a.x, a.y, apex.x, apex.y, b.x, b.y],
        Seg2::Cubic { p0, p1, p2, p3 } => [3., 4.].into_iter().chain([p0, p1, p2, p3].into_iter().flat_map(|p| [p.x, p.y])).collect(),
        Seg2::Bezier { n, p } => [3., f64::from(n) + 1.].into_iter()
            .chain(p[..=usize::from(n)].iter().flat_map(|p| [p.x, p.y])).collect(),
    }
}

fn loop_values(loop_: &OutlineLoop) -> impl Iterator<Item = f64> {
    [loop_.segs.len() as f64, loop_.pieces.len() as f64, loop_.joints.len() as f64].into_iter()
        .chain(loop_.pieces.iter().flat_map(|p| [flag(p.top), role_value(p.role), p.middle, flag(p.corner.is_some()),
            p.corner.unwrap_or(0.), p.first as f64, p.segs as f64]))
        .chain(loop_.joints.iter().flat_map(|q| [q.x, q.y])).chain(loop_.segs.iter().flat_map(segment))
}

fn cutter_values(cut: &CutterSection) -> impl Iterator<Item = f64> {
    [cut.middle, cut.from[0], cut.from[1], cut.to[0], cut.to[1], cut.axis_at.x, cut.axis_at.y, cut.axis_dir.x, cut.axis_dir.y,
        cut.spans.len() as f64, cut.joints.len() as f64, cut.segs.len() as f64].into_iter()
        .chain(cut.spans.iter().map(|&n| n as f64)).chain(cut.joints.iter().flat_map(|q| [q.x, q.y]))
        .chain(cut.segs.iter().flat_map(segment))
}

fn region_values(region: &SpaceRegion) -> impl Iterator<Item = f64> {
    [region.spans.len() as f64, region.joints.len() as f64, region.segs.len() as f64].into_iter()
        .chain(region.spans.iter().map(|&n| n as f64)).chain(region.joints.iter().flat_map(|q| [q.x, q.y]))
        .chain(region.segs.iter().flat_map(segment))
}

fn at(radius: f64, angle: f64) -> Point { [radius * angle.cos(), radius * angle.sin()] }

fn spline(degree: usize, perturbation: f64) -> Piece {
    let controls = (0..=degree).map(|i| {
        let x = 10. * i as f64 / degree as f64;
        [x, x * x / 10. + if i == degree / 2 { perturbation } else { 0. }]
    }).collect();
    let knots = (0..2 * (degree + 1)).map(|i| flag(i > degree)).collect();
    Piece::Spline { degree, knots, control: controls, role: Role::Flank }
}

fn main() {
    let pitch = TAU / 8.;
    row("indices", [0., 0.3].into_iter().flat_map(|zero| (0..8).flat_map(move |k| {
        let top = zero + f64::from(k) * pitch;
        [top, top + 0.4 * pitch, top - 0.4 * pitch, top + TAU, top - TAU].map(|angle| f64::from(tooth_at(8, zero, angle)))
    })).chain([tooth_at(8, 0., pitch / 2.), tooth_at(8, 0., -pitch / 2.), tooth_at(0, 0., 1.), tooth_at(8, f64::NAN, 0.),
        tooth_at(8, 0., f64::INFINITY)].map(f64::from)));

    let straight = StraightSpline { teeth: 6, major_diameter: 28., minor_diameter: 23., tooth_width: 6., root_round: 0.3,
        tip: TipCorner::Chamfer { size: 0.3 } }.outline(1e-3).unwrap();
    let (root, top) = straight.radii();
    row("straight-loop", loop_values(&outline_loop(straight.teeth(), straight.pitch_angle(), straight.tooth(), top, 0.25, straight.tolerance()).unwrap()));
    let space = space_section(&straight, 0., top + 0.5).unwrap();
    let (after, before) = space.corners;
    let cut = cutter_section(&space.floor, after, before, root, 5., top + 0.5, straight.tolerance()).unwrap().unwrap();
    row("straight-cutter", cutter_values(&cut));
    row("straight-region", region_values(&space_region(&space.floor, after, before, top + 0.5, straight.tolerance()).unwrap()));

    let floor_after = [4., 2.];
    let floor_before = [4., -2.];
    let floor = [Piece::Line { from: floor_after, to: floor_after, role: Role::Tip }, Piece::Spline { degree: 2,
        knots: vec![0., 0., 0., 0.5, 1., 1., 1.], control: vec![floor_after, [3., 2.], [3., -2.], floor_before], role: Role::Flank }];
    row("spline-cutter", cutter_values(&cutter_section(&floor, floor_after, floor_before, 3., 2., 6., 1e-6).unwrap().unwrap()));
    row("spline-region", region_values(&space_region(&floor, floor_after, floor_before, 6., 1e-6).unwrap()));

    let conic = Piece::Spline { degree: 2, knots: vec![0., 0., 0., 0.5, 1., 1., 1.],
        control: vec![[4., 0.], [4., 1.], [1., 4.], [0., 4.]], role: Role::Flank };
    let empty = Piece::Line { from: [4., 0.], to: [4., 0.], role: Role::Tip };
    row("spline-loop", loop_values(&outline_loop(4, FRAC_PI_2, &[empty, conic], 4., -0.2, 1e-6).unwrap()));

    for degree in [10, 12, 17] {
        let tooth = [spline(degree, 0.), Piece::Line { from: [10., 10.], to: [0., 0.], role: Role::Root }];
        let profile = outline_loop(1, TAU, &tooth, 20., 0., 1e-6).unwrap();
        row(&format!("high-{degree}"), loop_values(&profile));
    }
    let split = outline_loop(1, TAU, &[spline(10, 4.)], 20., 0., 1e-6).unwrap();
    row("split", loop_values(&split));

    let before = at(10., -FRAC_PI_2 - 0.6);
    let after = at(10., FRAC_PI_2 + 0.6);
    let floor = [Piece::Arc { centre: [0., 0.], radius: 10., start: FRAC_PI_2 + 0.6, sweep: -(PI + 1.2), role: Role::Root }];
    row("widths", [flag(cutter_section(&floor, after, before, 8., 5., 11., 1e-3).unwrap().is_none()),
        flag(cutter_section(&[], at(10., MOST_SPACE), at(10., 0.), 8., 5., 11., 1e-3).unwrap().is_none()),
        flag(cutter_section(&[], at(10., MOST_SPACE - 0.001), at(10., 0.), 8., 5., 11., 1e-3).unwrap().is_some())]);
    row("wide-region", region_values(&space_region(&floor, after, before, 11., 1e-3).unwrap()));
    row("near-full", region_values(&space_region(&[], at(10., 0.05), at(10., 0.1), 12., 1e-3).unwrap()));

    let curve = [Piece::Curve { points: vec![[1., 0.], [0., 1.]], role: Role::Flank }];
    let not_fitted = outline_loop(4, FRAC_PI_2, &curve, 1., 0., 1e-3).unwrap_err();
    let too_fine = outline_loop(1, TAU, &[spline(17, 0.)], 20., 0., 1e-14).unwrap_err();
    let broken = [Piece::Spline { degree: 3, knots: vec![], control: vec![[1., 0.], [0., 1.]], role: Role::Flank }];
    let invalid = outline_loop(4, FRAC_PI_2, &broken, 1., 0., 1e-3).unwrap_err();
    row("profile-refusals", [outline_loop(0, 1., straight.tooth(), top, 0., 1e-3).is_err(),
        outline_loop(2_001, 1., straight.tooth(), top, 0., 1e-3).is_err(),
        matches!(not_fitted.teeth_failure(), Some(TeethFailure::Refused(PlanRefusal::NotAProfile(ProfileWhy::NotFitted)))),
        matches!(invalid.teeth_failure(), Some(TeethFailure::Refused(PlanRefusal::NotAProfile(ProfileWhy::Spline(Why::NotASpline))))),
        matches!(too_fine.teeth_failure(), Some(TeethFailure::Refused(PlanRefusal::NotAProfile(ProfileWhy::Spline(Why::ToleranceTooFineForSize))))),
        space_region(&floor, after, before, 9., 1e-3).is_err(), space_region(&[], after, after, 11., 1e-3).is_err(),
        cutter_section(&[], [f64::NAN, 0.], before, 8., 5., 11., 1e-3).is_err()].map(flag));

    let base = EndChamfer { radius: 10., radial: 1., axial: 1., past: 0., flush: None };
    for (name, chamfer, margin, shaft) in [("shaft", base, 0.1, true), ("bore", base, 0.1, false),
        ("neck", EndChamfer { flush: Some(9.5), ..base }, 0.1, true),
        ("shoulder", EndChamfer { flush: Some(10.5), radial: 1.2, axial: 0.6, past: 0.4, ..base }, 0.17, false),
        ("unreached-neck", EndChamfer { flush: Some(7.), past: 0.2, ..base }, 0.1, true)] {
        let profile = chamfer_section(&chamfer, margin, shaft).unwrap();
        row(name, [profile.slope as f64, profile.points.len() as f64].into_iter().chain(profile.points.iter().flat_map(|p| [p.x, p.y])));
    }
    row("chamfer-refusals", [(EndChamfer { flush: Some(10.5), ..base }, 0.1, ChamferRefusal::NoCorner),
        (EndChamfer { radial: f64::NAN, ..base }, 0.1, ChamferRefusal::NotFinite),
        (EndChamfer { axial: 0., ..base }, 0.1, ChamferRefusal::NoSize),
        (EndChamfer { radial: 10.5, ..base }, 0.1, ChamferRefusal::ReachesAxis),
        (base, f64::INFINITY, ChamferRefusal::NotFinite)].map(|(input, margin, reason)| flag(chamfer_section(&input, margin, true) == Err(reason))));
    let plane = Frame { origin: [1., 2., 3.], x_axis: [0., 1., 0.], y_axis: [0., 0., 1.] };
    row("placement", [(-1., FRAC_PI_2), (2.5, -0.7)].into_iter().flat_map(|(inward, seam)| {
        let chart = chamfer_plane(&plane, inward, seam);
        chart.origin.into_iter().chain(chart.x_axis).chain(chart.y_axis)
    }));
}
