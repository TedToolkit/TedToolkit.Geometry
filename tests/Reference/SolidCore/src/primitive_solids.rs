// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the pinned primitive API factories and portable body queries.

use std::error::Error;

use solidcore::{
    Kernel, Vec3,
    primitive::api_primitives::{create_pyramid, create_sphere_no_pole, create_sphere_no_pole_with_tolerance},
    topology::Brep,
};
use solidcore_ops::Body;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    body("pyramid", create_pyramid(&mut k, Vec3::ZERO, 2., 3.)?, 1e-9)?;
    body("pyramid-moved", create_pyramid(&mut k, Vec3::new(5., -3., 2.), 5., 20.)?, 1e-9)?;
    body("sphere-default", create_sphere_no_pole(&mut k, Vec3::ZERO, 3.)?, 3e-5)?;
    body("sphere-tight", create_sphere_no_pole_with_tolerance(&mut k, Vec3::new(1., -2., 0.5), 3., 2e-7)?, 3e-6)?;
    print_row("refusals", [
        flag(create_pyramid(&mut k, Vec3::ZERO, 0., 3.).is_err()),
        flag(create_pyramid(&mut k, Vec3::ZERO, 2., -3.).is_err()),
        flag(create_sphere_no_pole_with_tolerance(&mut k, Vec3::ZERO, 0., 1e-5).is_err()),
        flag(create_sphere_no_pole_with_tolerance(&mut k, Vec3::ZERO, 3., 1e-12).is_err()),
        flag(create_sphere_no_pole_with_tolerance(&mut k, Vec3::ZERO, 3., f64::NAN).is_err()),
    ]);
    Ok(())
}

fn body(name: &str, brep: Brep, accuracy: f64) -> Result<(), Box<dyn Error>> {
    let body = Body::from_kernel(brep);
    let (record, _) = body.to_record()?;
    let mut row = vec![record.vertices.len() as f64, record.edges.len() as f64, record.faces.len() as f64,
        body.area(accuracy)?, body.volume(accuracy)?];
    for vertex in record.vertices {
        row.extend(vertex.point);
    }
    print_row(name, row);
    Ok(())
}

fn flag(value: bool) -> f64 {
    f64::from(u8::from(value))
}

fn print_row(name: &str, row: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for x in row {
        print!("\t{x:.17e}");
    }
    println!();
}
