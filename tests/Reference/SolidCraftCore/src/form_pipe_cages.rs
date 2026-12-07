// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::{form_cage::CageGeometry, form_pipe::{self as pipe, JunctionPort, Sweep}};
use solidcore_record::Vec3;

const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn xyz(value: Vec3) -> [f64; 3] { [value.x, value.y, value.z] }
fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn values(cage: CageGeometry) -> impl Iterator<Item = f64> {
    [cage.points.len() as f64, cage.faces.len() as f64].into_iter()
        .chain(cage.points.into_iter().flat_map(xyz))
        .chain(cage.faces.into_iter().flatten().map(|index| index as f64))
}

fn record_sweep(key: &str, sweep: Sweep) {
    row(key, values(sweep.cage)
        .chain([sweep.ends[0].len() as f64, sweep.ends[1].len() as f64])
        .chain(sweep.ends.into_iter().flatten().map(|id| id as f64))
        .chain(sweep.tangents.into_iter().flat_map(xyz)));
}

fn junction(key: &str, directions: &[Vec3], density: usize) {
    let center = Vec3::new(0.5, -1., 2.);
    let mut controls = Vec::new();
    let mut faces = 0;
    let mut ports = Vec::new();
    for (i, direction) in directions.iter().enumerate() {
        let radius = 0.75 + i as f64 * 0.125;
        let near = center + *direction * 4.;
        let far = center + *direction * 8.;
        let reverse = i % 2 == 1;
        let path = if reverse { [far, near] } else { [near, far] };
        let sweep = pipe::sweep(&path, radius, density, false, [reverse, !reverse]).expect("one open collar");
        let end = usize::from(reverse);
        ports.push(JunctionPort {
            direction: pipe::outward_port(sweep.tangents[end], end).expect("outward port"),
            ring: sweep.ends[end].iter().map(|&id| id + controls.len()).collect(), radius, reverse,
        });
        controls.extend(sweep.cage.points);
        faces += sweep.cage.faces.len();
    }
    let patch = pipe::append_junction(&controls, faces, center, &ports, density).expect("junction patch");
    row(key, [controls.len() as f64, faces as f64].into_iter().chain(values(patch)));
    if ports.len() == 3 {
        let too_many_faces = pipe::append_junction(&controls, 30_000, center, &ports, density).is_err();
        let wrong_density = pipe::append_junction(&controls, faces, center, &ports, density + 1).is_err();
        let too_few = pipe::append_junction(&controls, faces, center, &ports[..2], density).is_err();
        ports[1].ring = ports[0].ring.clone();
        let duplicate = pipe::append_junction(&controls, faces, center, &ports, density).is_err();
        ports[1].ring[0] = controls.len();
        let unknown = pipe::append_junction(&controls, faces, center, &ports, density).is_err();
        row("junction-refusals", [too_many_faces, wrong_density, too_few, duplicate, unknown].map(flag));
    }
}

fn main() {
    let straight = [O, Z * 5.];
    record_sweep("capped-straight", pipe::sweep(&straight, 1.25, 2, false, [true, true]).expect("full caps"));
    let bent = [O, Vec3::new(2., 1., 4.), Vec3::new(3., 5., 6.), Vec3::new(5., 6., 2.)];
    record_sweep("one-cap", pipe::sweep(&bent, 0.75, 1, false, [false, true]).expect("an open port"));
    let looped = [O, X * 5., Vec3::new(6., 4., 1.), Vec3::new(4., 6., 4.), Vec3::new(0., 4., 2.),
        Vec3::new(-1., 2., -1.), O];
    record_sweep("closed-twist", pipe::sweep(&looped, 0.4, 1, true, [true, true]).expect("corrected closed frame"));
    let long: Vec<_> = (0..321).map(|i| Z * f64::from(i)).collect();
    row("sweep-refusals", [
        flag(pipe::sweep(&[O, O], 1., 1, false, [true, true]).is_err()),
        flag(pipe::sweep(&[O, X, O], 1., 1, false, [true, true]).is_err()),
        flag(pipe::sweep(&bent, 1., 1, true, [true, true]).is_err()),
        flag(pipe::sweep(&[O, X, O], 1., 1, true, [true, true]).is_err()),
        flag(pipe::sweep(&straight, 0.04, 1, false, [true, true]).is_err()),
        flag(pipe::sweep(&straight, 1., 13, false, [true, true]).is_err()),
        flag(pipe::sweep(&long, 1., 12, false, [true, true]).is_err()),
    ]);
    junction("junction-three", &[X, Y, Z], 1);
    junction("junction-six", &[Z, -X, Y, -Z, X, -Y], 2);
}
