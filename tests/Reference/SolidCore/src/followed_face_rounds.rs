// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the followed planar and boss-foot rounds from fork_a96ce9f_offset_faces.rs.

use std::error::Error;
use solidcore::{Brep, Kernel, Vec3, blend::fillet_executive::api::fillet_edges,
    boolean::api_brep::boolean_union, kernel::UpstreamFixes,
    primitive::api_primitives::{create_box, create_cylinder}, query::api_queries::face_bounding_box,
    topology::{EdgeId, edge, vertex}};
use solidcore_ops::{Body, offset_faces, session, stitch::open_edges};
use solidcore_ops::history::{recorded, Made};
use super::{conical_apex_and_torus_offset::emit, coplanar_face_steps::emit_local_origins, sheet_thicken::emit_history};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    for (name, distance, radius, vertical, both) in [
        ("top-out", 1., 2., false, false), ("top-in", -1., 2., false, false),
        ("side-out", 2., 3., true, false), ("top-and-side", 1., 2., false, true),
        ("no-room", -25., 2., false, false),
    ] {
        let mut stock = if vertical { create_box(&mut k, Vec3::ZERO, 40., 30., 20.)? }
            else { create_box(&mut k, Vec3::ZERO, 60., 40., 20.)? };
        let sharp = stock.edges().ids().find(|&e| on_edge(&stock, e, |p| {
            p.y.abs() < 1e-9 && if vertical { (p.x - 40.).abs() < 1e-9 } else { (p.z - 20.).abs() < 1e-9 }
        })).ok_or("missing sharp edge")?;
        fillet_edges(&mut k, &mut stock, &[sharp], radius, 1, 1, 1.0)?;
        let body = Body::from_kernel(stock);
        let picked = {
            let (_, order) = body.to_record()?;
            let held = body.kernel();
            order.faces.iter().copied().enumerate().filter_map(|(i, face)| {
                let b = face_bounding_box(&k, &held, face, true).ok()?;
                ((vertical && (b.min().x - 40.).abs() < 1e-9) ||
                    (!vertical && (b.min().z - 20.).abs() < 1e-9) ||
                    (both && b.max().y.abs() < 1e-9)).then_some(i)
            }).collect::<Vec<_>>()
        };
        observe(name, &body, &picked, distance)?;
    }

    for (name, distance) in [("boss-out", 1.), ("boss-in", -1.), ("boss-in-deeper", -3.)] {
        let plate = create_box(&mut k, Vec3::ZERO, 60., 40., 10.)?;
        let boss = create_cylinder(&mut k, Vec3::new(30., 20., 10.), 10., 10.)?;
        let mut stock = boolean_union(&mut k, plate, boss)?;
        let foot = stock.edges().ids().find(|&e|
            edge::is_closed(&stock, e).is_ok_and(|closed| closed) &&
            on_edge(&stock, e, |p| (p.z - 10.).abs() < 1e-9)).ok_or("missing boss foot")?;
        fillet_edges(&mut k, &mut stock, &[foot], 2., 1, 1, 1.0)?;
        let body = Body::from_kernel(stock);
        let picked = {
            let (_, order) = body.to_record()?;
            let held = body.kernel();
            order.faces.iter().position(|&face| {
                face_bounding_box(&k, &held, face, true).is_ok_and(|b|
                    b.min().z > 11.9 && b.min().z < 19.9 && (b.max().z - 20.).abs() < 1e-9)
            }).ok_or("missing boss wall")?
        };
        observe(name, &body, &[picked], distance)?;
    }
    Ok(())
}

fn on_edge(body: &Brep, edge_id: EdgeId, pred: impl Fn(Vec3) -> bool) -> bool {
    edge::start_end_vertices(body, edge_id).is_ok_and(|(a, b)| [a, b].into_iter()
        .all(|v| v.and_then(|v| vertex::point(body, v).ok()).is_some_and(&pred)))
}

fn observe(name: &str, body: &Body, picked: &[usize], distance: f64) -> Result<(), Box<dyn Error>> {
    let (original, order) = body.to_record()?;
    println!("{name}-stock\t{}", serde_json::to_string(&original)?);
    let history = match recorded(body, &order, Made::Local { moved: picked }, || offset_faces(body, &order, picked, distance)) {
        Ok(history) => history,
        Err(error) => {
            eprintln!("{name}: {error:?}");
            emit(name, [0.]);
            return Ok(());
        }
    };
    emit_history(&format!("history-{name}"), body, &history, order.edges.len())?;
    let (record, order) = body.to_record()?;
    println!("{name}-moved\t{}", serde_json::to_string(&record)?);
    emit_local_origins(&format!("origins-{name}"), &history)?;
    let mut row = vec![1., order.faces.len() as f64, order.edges.len() as f64, record.vertices.len() as f64,
        open_edges(body)?.len() as f64, body.volume(1e-7)?, body.area(1e-7)?];
    row.extend(record.vertices.iter().flat_map(|vertex| vertex.point));
    emit(name, row);
    eprintln!("{name}: measured");
    Ok(())
}
