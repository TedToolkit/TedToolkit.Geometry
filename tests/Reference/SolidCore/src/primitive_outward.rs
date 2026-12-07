// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the primitive volume cases in topology/brep/primitive_outward.rs.

use solidcore::{
    Brep, Kernel, Point3, Result,
    mass::enclosure::{VolumeSign, volume_sign},
    primitive::api_primitives as p,
    topology::brep::primitive_outward::{Template, is_outward_primitive},
};

fn main() -> Result<()> {
    let mut k = Kernel::default();
    let zero = Point3::ZERO;
    let placed = Point3::new(1., 2., 3.);
    for (name, at, dims) in [
        ("box", placed, [2., 3., 4.]),
        ("box-origin", zero, [1., 1., 1.]),
        ("box-slender", Point3::new(-5.5, 0.1, 7.3), [0.3, 12., 0.7]),
        ("box-tiny", zero, [1e-3, 1e-3, 1e-3]),
        ("box-distant", Point3::new(1e3, -2e3, 5e2), [10., 20., 30.]),
    ] {
        let mut b = p::create_box(&mut k, at, dims[0], dims[1], dims[2])?;
        emit(&mut k, &mut b, name, Template::Block { origin: at, size: dims })?;
    }
    for (name, at, r, h) in [
        ("cylinder", placed, 3., 10.),
        ("cylinder-origin", zero, 5., 10.),
        ("cylinder-slender", Point3::new(-4., 7.5, 0.25), 0.4, 12.),
        ("cylinder-tiny", zero, 1e-3, 1e-3),
    ] {
        let mut b = p::create_cylinder(&mut k, at, r, h)?;
        emit(&mut k, &mut b, name, Template::Cylinder { origin: at, radius: r, height: h })?;
    }
    for (name, at, r) in [("sphere", placed, 5.), ("sphere-origin", zero, 0.75)] {
        let mut b = p::create_sphere(&mut k, at, r)?;
        emit(&mut k, &mut b, name, Template::Sphere { center: at, radius: r })?;
    }
    for (name, at, major, minor) in [("torus", placed, 10., 3.), ("torus-near-horn", zero, 2., 1.5)] {
        let mut b = p::create_torus(&mut k, at, major, minor)?;
        emit(&mut k, &mut b, name, Template::Torus { center: at, major, minor })?;
    }

    let mut box_body = p::create_box(&mut k, zero, 1., 1., 1.)?;
    for (name, template) in [
        ("near-box", Template::Block { origin: Point3::new(1e-8, 0., 0.), size: [1., 1., 1.] }),
        ("wrong-origin", Template::Block { origin: Point3::new(500., 0., 0.), size: [1., 1., 1.] }),
        ("wrong-kind", Template::Sphere { center: zero, radius: 1. }),
        ("zero-width", Template::Block { origin: zero, size: [0., 1., 1.] }),
        ("nonfinite-width", Template::Block { origin: zero, size: [f64::NAN, 1., 1.] }),
        ("horn", Template::Torus { center: zero, major: 1., minor: 1. }),
    ] {
        emit(&mut k, &mut box_body, name, template)?;
    }
    let mut cylinder = p::create_cylinder(&mut k, zero, 1., 1.)?;
    for (name, origin, radius) in [
        ("near-cylinder", Point3::new(1e-9, 0., 0.), 1.),
        ("wrong-radius", zero, 300.),
        ("negative-radius", zero, -1.),
    ] {
        emit(&mut k, &mut cylinder, name, Template::Cylinder { origin, radius, height: 1. })?;
    }
    Ok(())
}

fn emit(k: &mut Kernel, b: &mut Brep, name: &str, template: Template) -> Result<()> {
    let certified = u8::from(is_outward_primitive(k, b, &template)?);
    let sign = match volume_sign(k, b) {
        Ok(VolumeSign::Positive(_)) => 1,
        Ok(VolumeSign::Negative(_)) => -1,
        Ok(VolumeSign::Undecided(_)) => 0,
        Err(_) => -2,
    };
    println!("{name}\t{certified}\t{sign}");
    Ok(())
}
