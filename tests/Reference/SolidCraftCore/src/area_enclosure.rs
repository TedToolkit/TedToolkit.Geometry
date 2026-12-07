// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures total and selected-face area enclosures from mass/enclosure.rs.

use solidcore::kernel::UpstreamFixes;
use solidcore::mass::enclosure::{
    EnclosureStop, Quantity, VolumeEnclosure, enclose_face_area, enclose_face_area_relative,
    enclose_quantity,
};
use solidcore::primitive::api_primitives::{
    create_box, create_cone, create_planar_circle, create_sphere,
};
use solidcore::surface::surface::SurfaceKind;
use solidcore::topology::brep::mirror::transform_matrix;
use solidcore::{Kernel, Point3};
use std::error::Error;

fn emit(key: &str, target: f64, bounds: VolumeEnclosure) {
    let stop = match bounds.stop {
        EnclosureStop::Reached => 0,
        EnclosureStop::Floor => 1,
        EnclosureStop::Budget => 2,
        EnclosureStop::Exhausted => 3,
        EnclosureStop::Settled => unreachable!("a width request has no sign stop"),
    };
    println!("{key}\t{target:.17e}\t{:.17e}\t{:.17e}\t{stop}", bounds.lo, bounds.hi);
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let mut bx = create_box(&mut k, Point3::ZERO, 2., 3., 4.)?;
    let top = bx.faces().iter().find(|(_, face)| {
        face.surface.as_ref().is_some_and(|surface| {
            surface.evaluate_point(&k, face.uv_domain.mid()).is_ok_and(|p| p.z == 4.)
        })
    }).expect("top face").0;
    emit("box", 1e-6, enclose_quantity(&k, &mut bx, Quantity::Area, 1e-6)?);
    emit("selected-top", 1e-6, enclose_face_area(&k, &mut bx, &[top], 1e-6)?);
    emit("repeated-top-relative", 1e-4,
        enclose_face_area_relative(&k, &mut bx, &[top, top], 1e-4)?);

    let mut disk = create_planar_circle(&mut k, Point3::ZERO, 2.)?;
    emit("disk-sheet", 0.02, enclose_quantity(&k, &mut disk, Quantity::Area, 0.02)?);

    let mut cone = create_cone(&mut k, Point3::ZERO, 2., 1., 2.)?;
    let wall = cone.faces().iter().find(|(_, face)| {
        face.surface.as_ref().is_some_and(|surface| matches!(surface.kind(), SurfaceKind::Cone(_)))
    }).expect("frustum wall").0;
    emit("frustum-wall", 0.05, enclose_face_area(&k, &mut cone, &[wall], 0.05)?);
    transform_matrix(&mut k, &mut cone, &[
        [0.6, 0.8, 0., 0.],
        [-0.48, 0.36, 0.8, 0.],
        [0.64, -0.48, 0.6, 0.],
        [17., -8., 5., 1.],
    ], true)?;
    emit("frustum-tilted", 0.05, enclose_quantity(&k, &mut cone, Quantity::Area, 0.05)?);

    let mut sphere = create_sphere(&mut k, Point3::ZERO, 2.)?;
    emit("sphere-poles", 0.1, enclose_quantity(&k, &mut sphere, Quantity::Area, 0.1)?);
    Ok(())
}
