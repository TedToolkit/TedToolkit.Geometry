// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the cavity witness regressions in offset/wall_room.rs.

use std::error::Error;
use solidcore::{
    Kernel, Vec3,
    offset::wall_room::{WallRoom, shell_wall_room},
    primitive::api_primitives::{create_box, create_plane, create_sphere},
    query::api_queries::face_bounding_box,
    topology::{brep::p1, face::p1::flip_face_orientation},
};
use super::conical_apex_and_torus_offset::emit;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let mut box20 = create_box(&mut k, Vec3::ZERO, 20., 20., 20.)?;
    let faces = p1::faces(&box20, None)?;
    let top = faces.iter().copied().find(|&f| {
        face_bounding_box(&k, &box20, f, true).is_ok_and(|b| (b.min().z - 20.).abs() < 1e-9 && (b.max().z - 20.).abs() < 1e-9)
    }).ok_or("top face")?;
    for (name, wall) in [("open-block-room", 9.9), ("open-block-no-witness", 10.5)] {
        record(name, shell_wall_room(&mut k, &mut box20, &[top], wall)?);
    }
    record("all-open", shell_wall_room(&mut k, &mut box20, &faces, 50.)?);
    let mut ball = create_sphere(&mut k, Vec3::ZERO, 10.)?;
    record("ball-room", shell_wall_room(&mut k, &mut ball, &[], 9.)?);
    record("ball-no-witness", shell_wall_room(&mut k, &mut ball, &[], 10.5)?);
    let mut sheet = create_plane(&mut k, Vec3::ZERO, 10., 10.)?;
    let invalid_wall = shell_wall_room(&mut k, &mut box20, &[], -1.).is_err();
    let invalid_sheet = shell_wall_room(&mut k, &mut sheet, &[], 1.).is_err();
    for face in faces {
        flip_face_orientation(&mut box20, face).unwrap();
    }
    let invalid_orientation = shell_wall_room(&mut k, &mut box20, &[], 15.).is_err();
    emit("invalid", [f64::from(invalid_wall), f64::from(invalid_sheet), f64::from(invalid_orientation)]);
    Ok(())
}

fn record(name: &str, room: WallRoom) {
    match room {
        WallRoom::NotShown => emit(name, [0.]),
        WallRoom::NoWalls => emit(name, [2.]),
        WallRoom::Unmeasurable { face } => emit(name, [3., f64::from(face.index())]),
        WallRoom::Room { centre, clearance, gap } => emit(name, [1., centre.x, centre.y, centre.z, clearance, gap]),
    }
}
