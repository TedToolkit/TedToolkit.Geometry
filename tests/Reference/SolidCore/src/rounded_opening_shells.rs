// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the curved shell in fork_1b016ca_cavity_floor_under_opening.rs.

use solidcore::{
    Kernel, Vec3, blend::fillet_executive::api::fillet_edges, boolean::api_brep::boolean_union,
    kernel::UpstreamFixes, primitive::api_primitives::create_cylinder,
    query::{api_queries::face_bounding_box, edge::closest_point},
};
use solidcore_ops::{Body, Error as OpsError, offset::shell, session};
use solidcore_ops::history::{FaceOrigin, Made, recorded};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut kernel = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (key, offset) in [("round-crossing", 2.5), ("round-clear", 1.5), ("round-touch", 2.1)] {
        let base = create_cylinder(&mut kernel, Vec3::new(0., 0., -10.), 5., 10.)?;
        let boss = create_cylinder(&mut kernel, Vec3::new(offset, 0., 0.), 1.2, 10.)?;
        let mut part = boolean_union(&mut kernel, base, boss)?;
        let foot_point = Vec3::new(offset, 1.2, 0.);
        let mut foot = Vec::new();
        for edge in part.edges().ids() {
            if closest_point(&kernel, &part, edge, foot_point)?.is_some_and(|point| point.distance < 1e-6) {
                foot.push(edge);
            }
        }
        assert_eq!(foot.len(), 1);
        fillet_edges(&mut kernel, &mut part, &foot, 1.2, 1, 1, 1.0)?;
        part.refresh_cached_topology();
        let body = Body::from_kernel(part);
        let (input, order) = body.to_record()?;
        let opening = {
            let source = body.kernel();
            let mut indices = Vec::new();
            for (i, &face) in order.faces.iter().enumerate() {
                let bounds = face_bounding_box(&kernel, &source, face, true)?;
                if (bounds.min().z - 10.).abs() < 1e-9 && (bounds.max().z - 10.).abs() < 1e-9 {
                    indices.push(i);
                }
            }
            assert_eq!(indices.len(), 1);
            indices[0]
        };
        println!("{key}-input\t{}", serde_json::to_string(&input)?);
        if key == "round-touch" {
            match shell(&body, &order, &[opening], -0.5) {
                Err(OpsError::WallsTouch) => println!("touch-refusal\t{opening}\t1"),
                other => return Err(format!("{key}: expected WallsTouch, got {other:?}").into()),
            }
            continue;
        }
        println!("input-{key}\t{:.17e}\t{:.17e}", body.volume(1e-7)?, body.area(1e-7)?);

        let history = recorded(&body, &order, Made::Offset, || shell(&body, &order, &[opening], -0.5))
            .map_err(|error| format!("{key}: {error:?}"))?;
        assert!(body.is_manifold_solid()?);
        let [faces, edges, vertices] = body.counts()?;
        println!("{key}\t{opening}\t{faces}\t{edges}\t{vertices}\t{:.17e}\t{:.17e}", body.volume(1e-7)?, body.area(1e-7)?);

        // Select the boundary section shared by the inset torus and cylinder.
        let (wall, _) = body.to_record()?;
        print!("section-{key}");
        for edge in &wall.edges {
            let points = edge.vertices.map(|i| wall.vertices[i as usize].point);
            if points.iter().any(|point| point[2] > -0.5 + 1e-7) && points.iter().all(|[x, y, z]| {
                let rho = (x - offset).hypot(*y);
                let torus = (rho - 2.4).hypot(z - 1.2);
                (x.hypot(*y) - 4.5).abs() < 1e-7 && (torus - 1.7).abs() < 1e-7
            }) {
                for point in points {
                    for coordinate in point { print!("\t{coordinate:.17e}"); }
                }
            }
        }
        println!();

        let face_roles = history.faces.iter().map(|face| match face.origins.as_slice() {
            [] => -1,
            [FaceOrigin::Face(i)] => (2 * i) as i32,
            [FaceOrigin::OffsetOf(i)] => (2 * i + 1) as i32,
            _ => panic!("Unexpected source roles on {key}"),
        }).collect::<Vec<_>>();
        print!("face-origins-{key}");
        for role in &face_roles { print!("\t{role}"); }
        println!();
        print!("edge-origins-{key}");
        for (edge, origins) in wall.edges.iter().zip(&history.edges) {
            for vertex in edge.vertices {
                for coordinate in wall.vertices[vertex as usize].point { print!("\t{coordinate:.17e}"); }
            }
            assert_eq!(edge.uses.len(), 2);
            for side in &edge.uses { print!("\t{}", face_roles[side.face as usize]); }
            print!("\t{}", origins.len());
            for origin in origins { print!("\t{origin}"); }
        }
        println!();
    }
    Ok(())
}
