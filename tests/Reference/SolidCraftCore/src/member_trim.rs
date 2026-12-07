// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::frame_trim::{self as trim, End, Member, Refusal, Side, Target, TrimRefusal};
use solidcore_record::{Plane, Vec2, Vec3};

const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;
const ENDS: [Option<Plane>; 2] = [None, None];
const M: f64 = std::f64::consts::FRAC_1_SQRT_2;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn xyz(v: Vec3) -> [f64; 3] { [v.x, v.y, v.z] }
fn flag(v: bool) -> f64 { if v { 1. } else { 0. } }
fn refusal(why: Refusal) -> f64 {
    match why {
        Refusal::Degenerate => 1., Refusal::RunsAlong => 2., Refusal::WrongWay => 3.,
        Refusal::TooFar => 4., Refusal::EndsCross => 5., Refusal::FacesAway => 6.,
    }
}
fn check<T>(result: Result<T, Refusal>) -> f64 { result.err().map_or(0., refusal) }
fn sq(x: f64) -> Plane { Plane { origin: X * x, ..Plane::YZ } }
fn slant(x: f64, start: bool) -> Plane {
    Plane { origin: X * x, x: Z, y: Vec3::new(M, M, 0.) * if start { 1. } else { -1. } }
}
fn laid_out() -> Member {
    Member::along(&Plane { origin: O, x: Z, y: -Y }, O, X * 20., Vec2::new(-2., -3.), Vec2::new(4., 1.)).unwrap()
}
fn cross_member(z: f64) -> Member {
    let p = Vec3::new(10., -15., z);
    Member::along(&Plane { origin: p, x: X, y: -Z }, p, p + Y * 30., Vec2::new(-2., -3.), Vec2::new(2., 3.)).unwrap()
}

fn cut_row(key: &str, m: &Member, end: End, targets: &[Target<'_>], gap: f64) {
    match trim::trim(m, &ENDS, end, targets, gap) {
        Ok(cuts) => row(key, [0.].into_iter().chain(cuts.into_iter().flat_map(|cut| {
            if let Some(c) = cut {
                vec![1., c.origin.x, c.origin.y, c.origin.z, c.normal.x, c.normal.y, c.normal.z]
            } else {
                vec![0.]
            }
        }))),
        Err(TrimRefusal::Member { target, why }) => row(key, [1., refusal(why), target.map_or(-1., |i| i as f64)]),
        Err(TrimRefusal::SameEnd { first, second, end }) => row(key, [2., first as f64, second as f64, end as f64]),
        Err(TrimRefusal::MeetsNone) => row(key, [3.]),
    }
}

fn main() {
    let m = laid_out();
    let data = m.data();
    row("member-data", xyz(data.frame.origin).into_iter().chain(xyz(data.frame.x)).chain(xyz(data.frame.y))
        .chain(xyz(m.dir())).chain([m.length(), data.lo.x, data.lo.y, data.hi.x, data.hi.y,
            flag(Member::from_data(&data).unwrap() == m)]));
    let slanted = [Some(slant(3., true)), Some(slant(4., false))];
    let offset = trim::axis(&m, &slanted).unwrap();
    let basic = trim::axis(&m, &ENDS).unwrap();
    row("member-axis", xyz(offset.centre).into_iter().chain([offset.t0, offset.t1, offset.length])
        .chain(xyz(basic.centre)).chain([basic.t0, basic.t1, basic.length]));
    let extent = trim::extent(&m, &slanted).unwrap();
    let normal = trim::extent(&m, &ENDS).unwrap();
    row("member-extent", [extent.from, extent.to, flag(extent.cut[0]), flag(extent.cut[1]),
        normal.from, normal.to, flag(normal.cut[0]), flag(normal.cut[1])]);
    let mut wrong = data;
    wrong.dir = X * 2.;
    row("member-refusals", [
        check(Member::from_data(&wrong)),
        check(trim::axis(&m, &[None, Some(Plane::XY)])),
        check(trim::extent(&m, &[Some(sq(4.)), None])),
        check(trim::extent(&m, &[None, Some(sq(1_000_001.))])),
        check(trim::extent(&m, &[Some(slant(5., true)), Some(slant(4., false))])),
        check(trim::extent(&m, &[Some(slant(3., true)), Some(slant(4., true))])),
        check(trim::extent(&m, &[None, Some(Plane { origin: Vec3::new(f64::MAX, -f64::MAX, 0.), ..slant(4., false) })])),
    ]);
    cut_row("dual-targets", &m, End::Nearer,
        &[Target::Point(X * 2.), Target::Line { at: X * 19., along: X + Y }], 0.5);
    cut_row("plane-target", &m, End::End, &[Target::Plane(&sq(22.))], 0.25);
    let other = cross_member(0.);
    cut_row("butt-nearer", &m, End::Nearer,
        &[Target::Member { member: &other, ends: &ENDS, side: None }], 0.5);
    cut_row("butt-far", &m, End::End,
        &[Target::Member { member: &other, ends: &ENDS, side: Some(Side::Left) }], 0.5);
    cut_row("butt-away", &m, End::Start,
        &[Target::Member { member: &other, ends: &ENDS, side: Some(Side::Left) }], 0.5);
    cut_row("butt-miss", &m, End::Nearer,
        &[Target::Member { member: &cross_member(20.), ends: &ENDS, side: None }], 0.5);
    cut_row("same-end", &m, End::Nearer, &[Target::Plane(&Plane::XY), Target::Point(X * 2.), Target::Point(X * 3.)], 0.);
    cut_row("parallel-line", &m, End::Nearer, &[Target::Line { at: X * 3., along: X * 2. }], 0.);
    cut_row("invalid-line", &m, End::Nearer, &[Target::Line { at: X * 3., along: O }], 0.);
    cut_row("plane-miss", &m, End::Nearer, &[Target::Plane(&Plane::XY)], 0.);

    let run_on = |lo, hi, end| trim::run_on(&m, &ENDS, end, lo, hi, Vec2::new(0.5, -0.25)).unwrap();
    let first = run_on(Vec3::new(-4., -2., -2.), Vec3::new(3., 2., 3.), End::Nearer);
    let last = run_on(Vec3::new(22., -2., -2.), Vec3::new(30., 2., 3.), End::Nearer);
    row("run-on", [first, last].into_iter().flat_map(|r|
        [r.which as f64].into_iter().chain(xyz(r.cut.origin)).chain(xyz(r.cut.normal)).chain(xyz(r.keep)).chain(xyz(r.past))));
    let normals = [[1., 0., 0.], [0., 1., 0.], [1., 0., 0.], [-1., 0., 0.],
        [f64::NAN, 0., 0.], [-0.5, 0., 0.75_f64.sqrt()]];
    row("gap-moves", trim::gap_moves(&normals, 2.).into_iter().flatten());
}
