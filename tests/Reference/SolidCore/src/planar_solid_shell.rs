// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the signed solid wall operation in solidcore-ops/src/offset.rs.

use std::error::Error;
use solidcore::{Kernel, Vec3, eval::Frame, kernel::UpstreamFixes, math::Point2,
    primitive::api_primitives::create_box, prism::{extrude::extrude_region, profile::{Loop2, Region2, Seg2}},
    query::api_queries::face_bounding_box};
use solidcore_ops::{Body, Error as ShellError, session, shell, stitch::open_edges};
use super::conical_apex_and_torus_offset::emit;

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    for (name, wall, count) in [
        ("inward-closed", -1., 0), ("inward-one-open", -1., 1), ("inward-two-open", -1., 2),
        ("outward-closed", 1., 0), ("outward-one-open", 1., 1), ("outward-two-open", 1., 2),
        ("inward-opposite-walls", -1., 4), ("outward-opposite-walls", 1., 4),
        ("no-room", -4., 0), ("all-open", -1., 6), ("invalid", 0., 1),
    ] {
        let body = Body::from_kernel(create_box(&mut k, Vec3::ZERO, 8., 6., 4.)?);
        let (_, order) = body.to_record()?;
        let open = {
            let held = body.kernel();
            let top = order.faces.iter().position(|&f| {
                face_bounding_box(&k, &held, f, true).is_ok_and(|b| (b.min().z - 4.).abs() < 1e-9)
            }).ok_or("top face")?;
            let right = order.faces.iter().position(|&f| {
                face_bounding_box(&k, &held, f, true).is_ok_and(|b| (b.min().x - 8.).abs() < 1e-9)
            }).ok_or("right face")?;
            match count {
                6 => (0..6).collect(),
                4 => {
                    let bottom = order.faces.iter().position(|&f| {
                        face_bounding_box(&k, &held, f, true).is_ok_and(|b| b.max().z.abs() < 1e-9)
                    }).ok_or("bottom face")?;
                    (0..6).filter(|i| *i != top && *i != bottom).collect()
                }
                _ => [top, right][..count].to_vec(),
            }
        };
        let result = shell(&body, &order, &open, wall);
        match (name, result) {
            ("no-room", Err(ShellError::NoRoom))
            | ("all-open", Err(ShellError::Empty))
            | ("invalid", Err(ShellError::Argument)) => emit(name, [0.]),
            ("no-room" | "all-open" | "invalid", result) =>
                return Err(format!("{name}: unexpected result {result:?}").into()),
            (_, Err(error)) => return Err(format!("{name}: shell refused: {error}").into()),
            (_, Ok(())) => observe(name, &body)?,
        }
    }
    let [a, b, c] = [Point2::new(0., 0.), Point2::new(8., 0.), Point2::new(0., 6.)];
    let profile = Region2 { outer: Loop2 { segs: vec![
        Seg2::Line { a, b }, Seg2::Line { a: b, b: c }, Seg2::Line { a: c, b: a },
    ] }, holes: vec![] };
    let frame = Frame { origin: [10., -20., 30.], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    for (name, wall) in [("oblique-inward", -0.5), ("oblique-outward", 0.5)] {
        let body = Body::from_kernel(extrude_region(&mut k, &frame, &profile, 0., 4.)?);
        let (_, order) = body.to_record()?;
        shell(&body, &order, &[], wall).map_err(|e| format!("{name}: {e}"))?;
        observe(name, &body)?;
    }
    Ok(())
}

fn observe(name: &str, body: &Body) -> Result<(), Box<dyn Error>> {
    let (record, order) = body.to_record()?;
    let mut row = vec![1., order.faces.len() as f64, order.edges.len() as f64, record.vertices.len() as f64,
        open_edges(body)?.len() as f64, body.volume(1e-8)?, body.area(1e-8)?];
    row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
    emit(name, row);
    Ok(())
}
