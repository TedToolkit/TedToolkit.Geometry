// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::form_match::{self as form, Jet, MirrorColumns, Station, Target};
use solidcore_record::Vec3;

const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;
const FLAT: Jet = Jet { point: O, du: X, dv: Y, duu: O, duv: O, dvv: O };
const SIMPLE: Target = Target {
    corner: false, point: Vec3::new(9., 3., -2.), tangent: X, normal: Z, support: FLAT,
};
const FREE: Station = Station { across: [0., 1.], differential: false, direction: 1., vertex: false };
const LOCKED: Station = Station { vertex: true, ..FREE };
const DIFFERENTIAL: Station = Station { differential: true, ..LOCKED };
const POSITION: [f64; 6] = [1., 0., 0., 0., 0., 0.];
const V: [f64; 6] = [0., 0., 1., 0., 0., 0.];

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn xyz(value: Vec3) -> [f64; 3] { [value.x, value.y, value.z] }
fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn solve(key: &str, station: Station, target: Target, current: Jet, response: &[[f64; 6]],
    mirror: Option<&MirrorColumns>, order: usize, tolerance: f64) {
    let points = form::step([(station, target, FLAT, current)].into_iter(), &[response.to_vec()], mirror, order, tolerance, 4.)
        .expect("valid match step");
    row(key, points.into_iter().flat_map(xyz));
}

fn main() {
    let search = |target, interval| form::closest(Vec3::new(target, 0., 0.), interval,
        |t| Ok::<_, &str>(t), |&t| Vec3::new(t, 0., 0.)).expect("wrapped station");
    row("closest", [search(0.3, [0.9, 0.5]), search(0.8, [0.4, -0.65]), search(0.8, [0.1, 0.4])]);
    row("continuation", xyz(form::quadratic_extension(X * 4., X, O).expect("continued row")).into_iter().chain([
        flag(form::retain_station(O, X * 0.001, 0.01)), flag(form::retain_station(O, X * 0.0011, 0.01)),
        flag(form::quadratic_extension(Vec3::new(f64::NAN, 0., 0.), O, O).is_err()),
    ]));

    let tilted = Jet { dv: Y + Z, ..FLAT };
    let curved = Jet { duu: Z * 0.5, duv: Z * 0.125, dvv: Z * 0.25, ..FLAT };
    let flipped = Jet { dv: -Y, duv: curved.duv * -1., ..curved };
    let residual_target = Target { point: Z * 2., ..SIMPLE };
    row("residual-curved", form::residual(curved, residual_target, 2, 4.).expect("curved residual"));
    row("residual-angle", form::residual(tilted, residual_target, 1, 4.).expect("tilted tangent plane"));
    row("residual-flipped", form::residual(curved, Target { support: flipped, ..residual_target }, 2, 4.)
        .expect("orientation-independent residual"));
    let singular = Jet { dv: X, ..FLAT };
    row("residual-corner", form::residual(singular, Target { corner: true, ..residual_target }, 2, 4.)
        .expect("corner ignores differential"));
    row("residual-refusals", [
        flag(form::residual(singular, residual_target, 1, 4.).is_err()),
        flag(form::residual(curved, Target { support: singular, ..residual_target }, 2, 4.).is_err()),
        flag(form::residual(curved, residual_target, 1, -1.).is_err()),
        flag(form::residual(curved, residual_target, 3, 4.).is_err()),
    ]);

    solve("slides", FREE, SIMPLE, FLAT, &[POSITION], None, 0, 0.);
    solve("fixed", LOCKED, SIMPLE, FLAT, &[POSITION], None, 0, 0.);
    let mirrored = MirrorColumns::new(vec![1, 0], xyz(X)).expect("reciprocal reflection");
    solve("mirrored", LOCKED, SIMPLE, FLAT, &[POSITION, [0.; 6]], Some(&mirrored), 0, 0.);
    let self_mirror = MirrorColumns::new(vec![0], xyz(X)).expect("plane control");
    let refused = |target, response, mirror, order, diagonal| form::step([(LOCKED, target, FLAT, FLAT)].into_iter(),
        &[vec![response]], mirror, order, 0., diagonal).is_err();
    row("solve-refusals", [
        flag(refused(SIMPLE, POSITION, Some(&self_mirror), 0, 4.)),
        flag(refused(SIMPLE, [0.; 6], None, 0, 4.)),
        flag(refused(Target { point: O, ..SIMPLE }, [0.; 6], None, 0, 4.)),
        flag(refused(SIMPLE, POSITION, None, 0, 1e-7)),
        flag(MirrorColumns::new(vec![1, 1], xyz(X)).is_err()),
        flag(MirrorColumns::new(vec![0], xyz(O)).is_err()),
    ]);
    let anchored = Target { point: O, ..SIMPLE };
    solve("tangent", DIFFERENTIAL, anchored, tilted, &[POSITION, V], None, 1, 0.);
    solve("tangent-reversed", Station { direction: -1., ..DIFFERENTIAL }, anchored, tilted, &[POSITION, V], None, 1, 0.);
    let g2_target = Target { support: Jet { duu: Z * 2., duv: Z * 0.25, dvv: Z * -0.5, ..FLAT }, ..anchored };
    let uu = [0., 0., 0., 1., 0., 0.];
    let uv = [0., 0., 0., 0., 1., 0.];
    let vv = [0., 0., 0., 0., 0., 1.];
    solve("curvature", DIFFERENTIAL, g2_target, FLAT, &[POSITION, V, uu, uv, vv], None, 2, 0.);
    solve("qualified", DIFFERENTIAL, g2_target, Jet { duu: Z * 2.0001, ..g2_target.support },
        &[POSITION, V], None, 2, 0.05);
}
