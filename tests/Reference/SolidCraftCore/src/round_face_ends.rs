// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the real-body and bounded-probe cases in the pinned round_face tests.

use solidcore::{Vec3 as V, teeth::round_face as k};
use solidcore_ops::{Body, boolean::{BooleanOp, boolean}, make_cone, make_cylinder, round_face as ops};
use solidcore_record::{Plane, Vec3, round_face::End, shaft_spline::SeatFrame};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }
fn seat(z: f64, radius: f64, room: f64) -> SeatFrame {
    SeatFrame { plane: Plane { origin: Vec3::new(0., 0., z), x: Vec3::X, y: Vec3::Y },
        inward: 1., room, at: Vec3::new(radius, 0., z + room / 2.) }
}
fn cyl(z: f64, r: f64, h: f64) -> Body { make_cylinder([0., 0., z], r, h).unwrap() }
fn join(a: Body, b: Body) -> Body { boolean(a, b, BooleanOp::Union).unwrap().unwrap() }
fn cut(a: Body, b: Body) -> Body { boolean(a, b, BooleanOp::Subtract).unwrap().unwrap() }
fn extent(e: solidcore_record::round_face::Extent) -> [f64; 3] { [e.low, e.high, e.across] }
fn end(e: &End) -> [f64; 12] {
    [flag(e.free), flag(e.open), flag(e.out), e.through, flag(e.step), e.neck, e.end, e.rim, flag(e.cone),
        ops::end_run_out(e), ops::end_run_past(e, 0.1), ops::end_carried(e, 10., 12.)]
}

fn body_cases() {
    let at = seat(0., 10., 30.);
    let shaft = cyl(0., 10., 30.);
    row("shaft-extents", extent(ops::extent_in(&shaft, &at).unwrap()));
    row("shaft-bands", [flag(ops::whole_band(&shaft, &at, 10.).unwrap()),
        ops::whole_band(&shaft, &at, 4.).unwrap_err() as u8 as f64,
        ops::stands_over(&shaft, &at, 10., 10., 30., 35.).unwrap()]);
    row("shaft-free", end(&ops::past_end(&shaft, &at, 10., false, 9.)));
    let far = ops::far_end(&at);
    row("shaft-far", [far.plane.origin.z, far.inward, far.room, far.at.z].into_iter()
        .chain(end(&ops::past_end(&shaft, &far, 10., false, 9.))));

    let chamfer = join(shaft.copy().unwrap(), make_cone([0., 0., -1.], 9., 10., 1.).unwrap());
    row("chamfer", end(&ops::past_end(&chamfer, &at, 10., false, 9.5)));
    let neck = join(shaft.copy().unwrap(), cyl(-20., 6., 20.));
    row("neck", end(&ops::past_end(&neck, &at, 10., false, 9.)));
    let collar = join(shaft.copy().unwrap(), cyl(-5., 15., 5.));
    row("collar", end(&ops::past_end(&collar, &at, 10., false, 9.)));
    let shallow = join(shaft.copy().unwrap(), make_cone([0., 0., -20.], 8., 10., 20.).unwrap());
    row("long-taper", end(&ops::past_end(&shallow, &at, 10., false, 9.5)));
    let block = ops::grow_block(&collar, &at, 10., 2., 0., 0.5).unwrap();
    let far_block = ops::grow_block(&collar, &far, 10., -2., 1., 0.5).unwrap();
    row("collar-extent-and-block", [ops::stands_over(&collar, &at, 10., 10., -5., 0.).unwrap(),
        ops::stands_over(&collar, &at, 10., 16., -5., 0.).unwrap(),
        ops::stands_over(&collar, &at, 10., 10., 6., 5.).unwrap(),
        block.radius, block.from, block.to, far_block.radius, far_block.from, far_block.to, far_block.plane.origin.z]);

    let hub = cut(cut(cyl(-4., 20., 34.), cyl(-10., 5., 50.)), cyl(-10., 8., 10.));
    let bore = seat(0., 5., 30.);
    row("counterbore", end(&ops::past_end(&hub, &bore, 5., true, 5.5)));
    row("counterbore-band", [flag(ops::beside_clear(&hub, &bore, 5., 6.).unwrap()),
        flag(ops::beside_clear(&hub, &bore, 5., 9.).unwrap()),
        flag(ops::whole_band(&hub, &bore, 5.).unwrap())]);

    let moved = shaft.copy().unwrap();
    let matrix = [[0.8, 0., 0.6, 0.], [0., 1., 0., 0.], [-0.6, 0., 0.8, 0.], [8., 2., -5., 1.]];
    moved.transform(&matrix).unwrap();
    let posed = SeatFrame { plane: Plane { origin: Vec3::new(8., 2., -5.), x: Vec3::new(0.8, 0., 0.6), y: Vec3::Y }, ..at.clone() };
    row("rotated-seat", extent(ops::extent_in(&moved, &posed).unwrap()).into_iter()
        .chain([flag(ops::whole_band(&moved, &posed, 10.).unwrap())]));

    let invalid = SeatFrame { plane: Plane { y: Vec3::X, ..at.plane.clone() }, ..at.clone() };
    row("body-refusals", [
        ops::extent_in(&shaft, &invalid).unwrap_err() as u8 as f64,
        flag(ops::past_end(&shaft, &invalid, 10., false, 9.).open),
        ops::stands_over(&shaft, &at, f64::NAN, 10., 0., 3.).unwrap_err() as u8 as f64,
        ops::beside_clear(&shaft, &at, 10., 0.).unwrap_err() as u8 as f64,
        ops::grow_block(&shaft, &at, 10., f64::INFINITY, 0., 0.).unwrap_err() as u8 as f64,
    ]);
}

fn kernel_end(e: k::End) -> [f64; 9] {
    [flag(e.free), flag(e.open), flag(e.out), e.through, flag(e.step), e.neck, e.end, e.rim, flag(e.cone)]
}

fn probe_piece(across: f64, low: f64, high: f64) -> k::Met {
    k::Met::Piece { min: [-across, -across, low], max: [across, across, high] }
}

fn reading(key: &str, seat: &solidcore::teeth::seat::SeatFrame, radius: f64, bore: bool, reach: f64,
    extent: k::Extent, responses: &[k::Met]) {
    let mut asked = Vec::new();
    let result = k::past_end(seat, radius, bore, reach, Some(extent), &mut |p| {
        let i = asked.len() / 4;
        asked.extend([p.inner.unwrap_or(0.), p.outer, p.from, p.to]);
        responses.get(i).copied().unwrap_or(k::Met::Unread)
    });
    row(key, kernel_end(result).into_iter().chain([asked.len() as f64 / 4.]).chain(asked));
}

fn band_edge(circle: Option<k::Round>, line: bool, ends: Option<[V; 2]>, points: Vec<V>) -> k::BandEdge {
    k::BandEdge { index: 0, circle, line, ends, points }
}

fn kernel_cases() {
    let at = solidcore_convert::round_face::seat_frame(&seat(0., 10., 30.));
    let body = k::Extent { low: -1., high: 30., across: 10. };
    reading("unread-first", &at, 10., false, 9., body, &[k::Met::Unread]);
    reading("unread-depth", &at, 10., false, 9., body, &[k::Met::Nothing, k::Met::Unread, k::Met::Unread]);
    reading("scripted-chamfer", &at, 10., false, 9.5, body, &[
        k::Met::Nothing, probe_piece(10., -0.500011, -0.001), probe_piece(9.999989, -0.011, -0.000011),
        probe_piece(9.011, -1., -0.989), probe_piece(9.5, -0.511, -0.5), probe_piece(9.9, -0.111, -0.1),
    ]);
    let bore = k::Extent { low: -1., high: 30., across: 20. };
    reading("scripted-bore", &at, 5., true, 5.5, bore, &[
        k::Met::Nothing, probe_piece(5.5, -0.5, -0.001), probe_piece(5.06, -0.0625, -0.001),
        probe_piece(5.5, -0.5, -0.001), probe_piece(5.9, -0.9, -0.001),
    ]);
    let bad = k::stands_over(&at, 10., body, 3., 0., 1., &mut |_| k::Met::Unread).unwrap_err();
    let no_probe = k::stands_over(&at, 10., body, 10., 0., 1., &mut |_| panic!("unnecessary probe")).unwrap();
    let unread = k::beside_clear(&at, 10., 9., &mut |_| k::Met::Unread).unwrap_err();
    row("unread-queries", [bad as u8 as f64, no_probe, unread as u8 as f64]);

    let cylinder = k::Round { frame: at.plane.clone(), radius: 10. };
    let a = V::new(10., 0., 0.);
    let b = V::new(10., 0., 30.);
    let rim: Vec<_> = (1..24).map(|i| {
        let (s, c) = (std::f64::consts::TAU * f64::from(i) / 24.).sin_cos();
        V::new(10. * c, 10. * s, 0.)
    }).collect();
    let sampled = band_edge(None, false, Some([a, a]), rim);
    let seam = band_edge(None, true, Some([a, b]), vec![]);
    let across = k::Round { frame: solidcore::eval::Frame {
        origin: [10., 0., 15.], x_axis: [0., 1., 0.], y_axis: [0., 0., 1.],
    }, radius: 2. };
    let bore_edge = band_edge(Some(across), false, None, vec![]);
    let curved_seam = band_edge(None, false, Some([a, b]), vec![V::new(9., 1., 15.)]);
    let band = |edges| k::BandFace { cylinder: Some(cylinder.clone()), edges };
    row("classified-bands", [
        flag(k::whole_band(&at, 10., &[band(vec![sampled.clone(), seam.clone()])]).unwrap()),
        flag(k::whole_band(&at, 10., &[band(vec![seam.clone(), bore_edge])]).unwrap()),
        flag(k::whole_band(&at, 10., &[band(vec![sampled, curved_seam])]).unwrap()),
        flag(k::whole_band(&at, 10., &[band(vec![k::BandEdge::default()])]).unwrap()),
        k::whole_band(&at, 12., &[band(vec![seam])]).unwrap_err() as u8 as f64,
    ]);
}

fn main() {
    kernel_cases();
    body_cases();
}
