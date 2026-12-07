// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the planar cases in fork_1b016ca_cavity_floor_under_opening.rs.

use solidcore::{Brep, Kernel, Vec3, boolean::api_brep::{boolean_intersection, boolean_union}, kernel::UpstreamFixes,
    primitive::api_primitives::{create_box, create_pyramid}, query::api_queries::face_bounding_box};
use solidcore_ops::{Body, offset::shell, session};
use solidcore_ops::history::{FaceOrigin, Made, recorded};
use std::{collections::BTreeSet, error::Error};

fn main() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (key, offset) in [("rib-near", 0.15), ("rib-clear", 0.6)] {
        let stock = create_box(&mut k, Vec3::ZERO, 20., 20., 5.)?;
        let rib = create_box(&mut k, Vec3::new(offset, 2., 5.), 3., 16., 3.)?;
        let part = boolean_union(&mut k, stock, rib)?;
        observe(&k, part, key, 0, offset)?;
    }
    for (key, half_width) in [("drafted-crossing", 3.2), ("drafted-clear", 4.)] {
        let base = create_box(&mut k, Vec3::new(-8., -half_width, -4.), 16., 2. * half_width, 4.)?;
        let pyramid = create_pyramid(&mut k, Vec3::ZERO, 6., 3.)?;
        let limiter = create_box(&mut k, Vec3::new(-5., -5., 0.), 10., 10., 2.)?;
        let boss = boolean_intersection(&mut k, pyramid, limiter)?;
        let part = boolean_union(&mut k, base, boss)?;
        observe(&k, part, key, 2, 2.)?;
    }
    Ok(())
}

fn observe(k: &Kernel, mut part: Brep, key: &str, axis: usize, station: f64) -> Result<(), Box<dyn Error>> {
    part.refresh_cached_topology();
    let body = Body::from_kernel(part);
    let (input, order) = body.to_record()?;
    let open = {
        let source = body.kernel();
        let mut index = None;
        let coordinate = |p: Vec3| if axis == 0 { p.x } else { p.z };
        for (i, &face) in order.faces.iter().enumerate() {
            let bounds = face_bounding_box(k, &source, face, true)?;
            if (coordinate(bounds.min()) - station).abs() < 1e-9 && (coordinate(bounds.max()) - station).abs() < 1e-9 {
                if index.replace(i).is_some() { return Err("multiple openings matched".into()); }
            }
        }
        index.ok_or("opening face")?
    };
    println!("{key}-input\t{}", serde_json::to_string(&input)?);
    let history = recorded(&body, &order, Made::Offset, || shell(&body, &order, &[open], -0.5))
        .map_err(|error| format!("{key}: {error:?}"))?;
    if !body.is_manifold_solid()? { return Err(format!("{key} is not a closed solid").into()); }
    let [faces, edges, vertices] = body.counts()?;
    let (output, _) = body.to_record()?;
    let mut slit_edges = 0;
    let mut boundary_edges = Vec::new();
    let mut boundary_vertices = BTreeSet::new();
    for (i, edge) in output.edges.iter().enumerate() {
        if matches!(edge.uses.as_slice(), [a, b] if a.face == b.face && a.r#loop == b.r#loop &&
            a.position.abs_diff(b.position) == 1 && a.upper != b.upper)
        {
            slit_edges += 1;
        } else {
            boundary_edges.push(i);
            boundary_vertices.extend(edge.vertices);
        }
    }
    let slit_vertices = vertices - boundary_vertices.len();
    println!("{key}\t{open}\t{faces}\t{edges}\t{vertices}\t{:.17e}\t{:.17e}\t{slit_edges}\t{slit_vertices}",
        body.volume(1e-7)?, body.area(1e-7)?);
    let mut counts = vec![0; order.faces.len() * 2];
    for face in &history.faces {
        for origin in &face.origins {
            match *origin {
                FaceOrigin::Face(i) => counts[2*i] += 1,
                FaceOrigin::OffsetOf(i) => counts[2*i+1] += 1,
                FaceOrigin::AlongEdge(_) => (),
            }
        }
    }
    print!("history-{key}");
    for count in counts { print!("\t{count}"); }
    println!("\t{}", history.faces.iter().filter(|face| face.origins.is_empty()).count());

    print!("edge-history-{key}");
    for index in boundary_edges {
        let edge = &output.edges[index];
        for vertex in edge.vertices {
            for coordinate in output.vertices[vertex as usize].point {
                print!("\t{coordinate:.17e}");
            }
        }
        let origins = &history.edges[index];
        print!("\t{}", origins.len());
        for origin in origins { print!("\t{origin}"); }
    }
    println!();
    Ok(())
}
