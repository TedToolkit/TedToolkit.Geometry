// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::form_pipe as pipe;
use solidcore_record::Vec3;

const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
fn xyz(value: Vec3) -> [f64; 3] { [value.x, value.y, value.z] }
fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn main() {
    let near = pipe::JOIN_TOLERANCE * 0.5;
    let a = [O, O, X];
    let b = [X + Y * near, X + Y];
    let c = [X + Y, O, X + Y];
    let result = pipe::prepare_network(&[&a, &b, &c]).expect("canonical network");
    row("network", [result.nodes.len() as f64, result.paths.len() as f64].into_iter()
        .chain(result.nodes.into_iter().flat_map(xyz))
        .chain(result.ends.into_iter().flatten().map(|i| i as f64))
        .chain(result.paths.into_iter().flat_map(|path| {
            [path.len() as f64].into_iter().chain(path.into_iter().flat_map(xyz))
        })));
    let oversized = vec![X; 16_385];
    row("network-refusals", [
        flag(pipe::prepare_network(&[]).is_err()),
        flag(pipe::prepare_network(&[&[O, O]]).is_err()),
        flag(pipe::prepare_network(&[&[O, X * 100_001.]]).is_err()),
        flag(pipe::prepare_network(&[&[O, Vec3::new(f64::NAN, 0., 0.)]]).is_err()),
        flag(pipe::prepare_network(&[&[O, X * (pipe::JOIN_TOLERANCE * 0.9)]]).is_err()),
        flag(pipe::prepare_network(&[&oversized, &oversized]).is_err()),
    ]);
    let tangent = Vec3::new(1., -4., 2.);
    row("outward", xyz(pipe::outward_port(tangent, 0).expect("start port")).into_iter()
        .chain(xyz(pipe::outward_port(tangent, 1).expect("end port")))
        .chain([flag(pipe::outward_port(tangent, 2).is_err()), flag(pipe::outward_port(O, 0).is_err())]));

    let path = [O, X * 2., X * 2. + Y * 3., X * 6. + Y * 3.];
    row("trim", [pipe::length(&path).expect("path length")].into_iter().chain(
        pipe::trim(&path, 1.5, 2.).expect("retain guided bends").into_iter().flat_map(xyz)));
    row("path-refusals", [
        flag(pipe::length(&[O]).is_err()), flag(pipe::trim(&path, -1., 0.).is_err()),
        flag(pipe::trim(&[O, X * 10.], 4., 5.).is_err()),
        flag(pipe::sample(&[(&[O, O], true)], 1, 0).is_err()),
        flag(pipe::sample(&[(&path, true)], 0, 0).is_err()),
        flag(pipe::sample(&[(&path, true)], 1, 4).is_err()),
    ]);
    let long = [X * 2. + Y * 6., X * 2.];
    row("samples-reversed", pipe::sample(&[(&[O, X * 2.], true), (&long, false)], 2, 0)
        .expect("weighted path samples").into_iter().flat_map(xyz));
    row("samples-tie", pipe::sample(&[(&[O, X], true), (&[X, X * 2.], true)], 1, 3)
        .expect("stable first tie").into_iter().flat_map(xyz));
    let direction = |degrees: f64| {
        let (sin, cos) = degrees.to_radians().sin_cos();
        Vec3::new(cos, sin, 0.)
    };
    row("clearance", [
        pipe::clearance(&[]).expect("no branches"),
        pipe::clearance(&[([O, X], 2.), ([O, -X], 4.)]).expect("opposed"),
        pipe::clearance(&[([O, X], 2.), ([O, Y], 3.)]).expect("right angle"),
        pipe::clearance(&[([O, X], 2.), ([O, direction(10.1)], 2.)]).expect("shallow valid angle"),
        flag(pipe::clearance(&[([O, X], 2.), ([O, direction(9.9)], 2.)]).is_err()),
        flag(pipe::clearance(&[([O, X], 2.); 7]).is_err()),
        flag(pipe::clearance(&[([O, X], 0.09)]).is_err()),
        flag(pipe::clearance(&[([O, O], 0.1)]).is_err()),
    ]);
}
