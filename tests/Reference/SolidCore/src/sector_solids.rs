// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the pinned partial-rotation and tilted-end primitive factories.

use std::error::Error;

use solidcore::{
    Brep, Kernel, Vec3,
    primitive::api_primitives::{
        ConeEllipticEnds, create_cone_elliptic_ends, create_cylindrical_box,
        create_partial_cone, create_partial_cylinder, create_partial_sphere, create_partial_torus,
    },
    topology::brep::{p1::{edges, faces, vertices}, p2::is_manifold_solid},
};
use solidcore_ops::Body;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let origin = Vec3::new(1., -2., 0.5);
    for (name, brep) in [
        ("sphere", create_partial_sphere(&mut k, origin, 4., -30., 120.)),
        ("quadrant-sphere", create_partial_sphere(&mut k, origin, 5., 0., 90.)),
        ("cylinder", create_partial_cylinder(&mut k, origin, 2.75, 4.5, -80., 155.)),
        ("cone", create_partial_cone(&mut k, origin, 2.5, 1.2, 5., 15., 145.)),
        ("top-apex", create_partial_cone(&mut k, origin, 3., 0., 5., 20., 150.)),
        ("base-apex", create_partial_cone(&mut k, origin, 0., 3., 5., 20., 150.)),
        ("torus", create_partial_torus(&mut k, origin, 4., 1.5, 300., 430.)),
        ("horn", create_partial_torus(&mut k, origin, 3., 3., 20., 150.)),
        ("full-cone", create_partial_cone(&mut k, origin, 3., 2., 5., 45., 405.)),
        ("near-full-cone", create_partial_cone(&mut k, origin, 3., 2., 5., 45., 404.999995)),
        ("hollow-quadrant", create_cylindrical_box(&mut k, origin, 4., 1., 2., 0., 90.)),
        ("hollow-reflex", create_cylindrical_box(&mut k, origin, 6., 2., 3., -50., 230.)),
    ] {
        emit(name, brep)?;
    }

    let cut = ConeEllipticEnds {
        front_radius: 3., rear_radius: 2., height: 6.,
        front_y_tilt_deg: 10., rear_y_tilt_deg: -7.,
        front_x_tilt_deg: 12., rear_x_tilt_deg: 16., end_caps: true,
    };
    emit("elliptic", create_cone_elliptic_ends(&mut k, &cut))?;
    emit("elliptic-open", create_cone_elliptic_ends(&mut k, &ConeEllipticEnds {
        rear_radius: 3., end_caps: false, ..cut
    }))?;
    emit("elliptic-apex", create_cone_elliptic_ends(&mut k, &ConeEllipticEnds {
        rear_radius: 0., end_caps: false, ..cut
    }))?;

    let refuses = [
        create_partial_sphere(&mut k, origin, -4., 15., 105.),
        create_partial_cone(&mut k, origin, 1., 1., 0., 0., 90.),
        create_partial_torus(&mut k, origin, 2., 3., 20., 150.),
        create_cone_elliptic_ends(&mut k, &ConeEllipticEnds { rear_radius: 0., ..cut }),
        create_cylindrical_box(&mut k, origin, 4., 2., 1., 0., 90.),
        create_cylindrical_box(&mut k, origin, 4., 1., 2., 0., 360.00001),
        create_cylindrical_box(&mut k, origin, 4., 1., 2., 0., 360.),
    ];
    print_row("refusals", refuses.map(|result| u8::from(result.is_err()) as f64));
    Ok(())
}

fn emit(name: &str, result: solidcore::Result<Brep>) -> Result<(), Box<dyn Error>> {
    let brep = result.map_err(|error| format!("{name}: {error}"))?;
    let solid = is_manifold_solid(&brep)?;
    let mut row = vec![
        vertices(&brep, None)?.len() as f64, edges(&brep, None)?.len() as f64, faces(&brep, None)?.len() as f64,
        u8::from(solid) as f64,
    ];
    let body = Body::from_kernel(brep);
    row.push(body.area(1e-7).map_err(|error| format!("{name} area: {error}"))?);
    row.push(if solid { body.volume(1e-7).map_err(|error| format!("{name} volume: {error}"))? } else { 0. });
    print_row(name, row);
    Ok(())
}

fn print_row(name: &str, row: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for x in row {
        print!("\t{x:.17e}");
    }
    println!();
}
