// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays through-hole offsets in issue_865_whole_offset_of_holed_plate.rs and issue_1442_offset_walls_touch.rs.

use solidcore::{Brep, Kernel, Vec3, boolean::api_brep::boolean_difference, error::offset::OffsetFailure,
    kernel::UpstreamFixes, offset::offset_executive::p2::{OffsetOptions, offset_brep_simple},
    primitive::api_primitives::{create_box, create_cylinder}, query::api_queries::face_bounding_box};
use solidcore_ops::{Body, Error as OpsError, offset::shell, session};
use solidcore_ops::history::{FaceOrigin, History, Made, recorded};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (key, y, second) in [("whole-crossing", 2.5, false), ("whole-uncut", 2.5, true),
        ("whole-clear", 4.6, false), ("whole-tangent", 4.5, false)] {
        let mut body = plate(&mut k, [30., 20., 6.], [15., y, 1.5], second, false)?;
        let (record, _) = solidcore_convert::brep::to_record(&mut k, &mut body)?;
        println!("{key}-input\t{}", serde_json::to_string(&record)?);
        let options = OffsetOptions { distance: -1.5, extend_convex_edges: true, merge_results: true };
        match offset_brep_simple(&mut k, &mut body, options) {
            Ok(result) => emit(key, -1.5, None, &Body::from_kernel(result))?,
            Err(e) if matches!(e.root_cause().offset_failure(), Some(OffsetFailure::WallsTouch { .. })) =>
                println!("{key}\t1\t-1.5\t-1"),
            Err(e) => return Err(format!("{key}: {e:?}").into()),
        }
    }
    for (key, height, hole, notched, thickness) in [
        ("shell-crossing", 10., [4.5, 20., 2.], false, -1.5), ("shell-clear", 10., [5.5, 20., 2.], false, -1.5),
        ("shell-tangent", 10., [5., 20., 2.], false, -1.5), ("shell-closed-crossing", -1., [4.5, 20., 2.], false, -1.5),
        ("notch-thin", 0., [22.5, 7., 3.], true, -1.5), ("notch-touch", 0., [22.5, 7., 3.], true, -2.),
        ("notch-crossing", 0., [22.5, 7., 3.], true, -2.5),
    ] {
        let solid = plate(&mut k, [if notched { 60. } else { 40. }, 40., 10.], hole, false, notched)?;
        let body = Body::from_kernel(solid);
        let (record, order) = body.to_record()?;
        let cap = if height < 0. { None } else {
            let solid = body.kernel();
            let mut cap = None;
            for (index, &id) in order.faces.iter().enumerate() {
                let bounds = face_bounding_box(&k, &solid, id, true)?;
                if (bounds.min().z - height).abs() < 1e-8 && (bounds.max().z - height).abs() < 1e-8 {
                    if cap.replace(index).is_some() { return Err("multiple opening faces".into()); }
                }
            }
            Some(cap.ok_or("opening face")?)
        };
        println!("{key}-input\t{}", serde_json::to_string(&record)?);
        match recorded(&body, &order, Made::Offset, || shell(&body, &order, cap.as_slice(), thickness)) {
            Ok(history) => {
                emit(key, thickness, cap, &body)?;
                emit_history(key, &history, order.faces.len(), order.edges.len());
            }
            Err(OpsError::WallsTouch) => println!("{key}\t1\t{thickness}\t{}", cap.map_or(-1, |id| id as i64)),
            Err(e) => return Err(format!("{key}: {e:?}").into()),
        }
    }
    Ok(())
}

fn plate(k: &mut Kernel, [width, depth, height]: [f64; 3], [x, y, radius]: [f64; 3], second: bool, notched: bool)
    -> Result<Brep, Box<dyn Error>>
{
    let stock = create_box(k, Vec3::ZERO, width, depth, height)?;
    let tool = create_cylinder(k, Vec3::new(x, y, -5.), radius, height + 10.)?;
    let mut body = boolean_difference(k, stock, tool)?;
    if second {
        let tool = create_cylinder(k, Vec3::new(15., 12., -5.), 1., height + 10.)?;
        body = boolean_difference(k, body, tool)?;
    }
    if notched {
        let tool = create_box(k, Vec3::new(25., -5., -5.), 10., 10., 20.)?;
        body = boolean_difference(k, body, tool)?;
    }
    body.refresh_cached_topology();
    Ok(body)
}

fn emit(key: &str, distance: f64, cap: Option<usize>, result: &Body) -> Result<(), Box<dyn Error>> {
    if !result.is_manifold_solid()? { return Err(format!("{key}: result is not a manifold solid").into()); }
    let [faces, edges, vertices] = result.counts()?;
    println!("{key}\t0\t{distance}\t{}\t{faces}\t{edges}\t{vertices}\t{:.17e}\t{:.17e}",
        cap.map_or(-1, |id| id as i64), result.area(1e-7)?, result.volume(1e-7)?);
    Ok(())
}

fn emit_history(key: &str, history: &History, source_faces: usize, source_edges: usize) {
    let mut faces = vec![0; 2 * source_faces];
    let mut edges = vec![0; source_edges];
    for face in &history.faces {
        for origin in &face.origins {
            match *origin {
                FaceOrigin::Face(i) => faces[2 * i] += 1,
                FaceOrigin::OffsetOf(i) => faces[2 * i + 1] += 1,
                FaceOrigin::AlongEdge(_) => (),
            }
        }
    }
    for edge in &history.edges {
        for &origin in edge { edges[origin] += 1; }
    }
    print!("history-{key}\t{}\t{}\t{}\t{}", history.faces.len(), history.edges.len(),
        history.faces.iter().filter(|face| face.origins.is_empty()).count(),
        history.edges.iter().filter(|edge| edge.is_empty()).count());
    for count in faces.into_iter().chain(edges) { print!("\t{count}"); }
    println!();
}
