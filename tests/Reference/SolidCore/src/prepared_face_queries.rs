// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

#[allow(dead_code)]
mod face_loop_validation;

use solidcore::{
    Kernel, error::EntityRef, math::{Point2, Point3, Vec3},
    query::brep::{BrepQuery, Ray},
    topology::{face::p2::outer_loops, loopuse},
    surface::surface_cache::face_context::{
        FaceQueries, PreparedFaceQueries, prepare_face_surface_cache, prepare_face_surface_cache_state,
    },
};

#[derive(Clone, Copy, Debug, PartialEq)]
enum Handle {
    Surface,
    Topology(EntityRef),
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut kernel = Kernel::default();
    let record = face_loop_validation::make_face(0);
    let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true)?;
    let face = order.faces[0];
    body.face_mut(face)?.tolerance = 2e-4;
    body.edge_mut(order.edges[1])?.tolerance = 5e-3;
    body.vertex_mut(order.vertices[0])?.tolerance = 1e-2;
    let face_handle = Handle::Topology(EntityRef::Face(face));
    let handle_of = |entity| Ok(Handle::Topology(entity));
    let entity_of = |handle| match handle {
        Handle::Topology(entity) => Ok(entity),
        Handle::Surface => unreachable!("The independent surface handle is used only by the cache"),
    };

    let state = prepare_face_surface_cache_state(&kernel, &mut body, face, Handle::Surface, &handle_of, &entity_of)?;
    let mut cache = prepare_face_surface_cache(&kernel, &mut body, face, Handle::Surface, &handle_of, &entity_of)?;
    assert_ne!(state.face()?, Some(Handle::Surface));
    assert_eq!(cache.face()?, Some(face_handle));
    assert!(cache.tree().is_some());
    cache.point_test_enabled = true;
    cache.face_was_modified = false;

    let queries = PreparedFaceQueries::new(&body, face, &handle_of)?;
    assert!(queries.face_zone_tol_3d(Handle::Surface).is_err());
    row("face-zone", vec![queries.face_zone_tol_3d(face_handle)?]);
    for (key, u, v, tolerance) in [
        ("interior", 4., 3., 0.),
        ("hole", 2., 3., 0.),
        ("edge", 1., 3., 0.),
        ("vertex", 1., 2., 0.),
        ("outer", 11., 4., 0.),
        ("off-chart", -3., 4., 0.),
        ("vertex-source", 1.0005, 2.0005, 1e-3),
        ("vertex-owner", 0.004, 0.003, 0.),
        ("edge-face", 4., 0.0001, 0.),
        ("edge-source", 4., 0.00055, 1e-3),
        ("edge-owner", 9.998, 5., 0.),
    ] {
        let uv = Point2::new(u, v);
        let result = queries.face_point_classify(&kernel, face_handle, uv, tolerance)?;
        assert_eq!(result, queries.face_point_classify_fast_drop(&kernel, face_handle, uv, tolerance)?);
        assert_eq!(result, cache.point_classify_with(&kernel, uv, tolerance, &queries)?);
        let (accepted, object) = cache.point_test_with(&kernel, uv, Some(tolerance), Some(&queries))?;
        assert_eq!(accepted, matches!(result.0, 102..=104));
        assert_eq!(object, result.1);
        let index = match result.1 {
            Some(Handle::Topology(EntityRef::Face(id))) => order.faces.iter().position(|&x| x == id),
            Some(Handle::Topology(EntityRef::Edge(id))) => order.edges.iter().position(|&x| x == id),
            Some(Handle::Topology(EntityRef::Vertex(id))) => order.vertices.iter().position(|&x| x == id),
            None => None,
            unexpected => panic!("Unexpected classified handle: {unexpected:?}"),
        };
        row(key, vec![u, v, tolerance, f64::from(result.0), index.map_or(-1., |i| i as f64)]);
    }

    // Matches the read-only early exits in query/face/p2.rs.
    let edge_uses: Vec<_> = body.edgeuses().iter().map(|(id, _)| id).collect();
    for id in edge_uses {
        body.edgeuse_mut(id)?.uv_trim_curve = None;
    }
    let queries = PreparedFaceQueries::new(&body, face, &handle_of)?;
    let outside = queries.face_point_classify(&kernel, face_handle, Point2::new(-3., 4.), 0.)?;
    let vertex = queries.face_point_classify(&kernel, face_handle, Point2::new(0., 0.), 0.)?;
    assert_eq!(vertex.1, Some(Handle::Topology(EntityRef::Vertex(order.vertices[0]))));
    let refused = queries.face_point_classify(&kernel, face_handle, Point2::new(4., 3.), 0.).is_err();
    row("missing-trims", vec![f64::from(outside.0), f64::from(vertex.0), f64::from(refused)]);

    let (mut ordered_body, ordered_ids) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true)?;
    let ordered_face = ordered_ids.faces[0];
    let outer = outer_loops(&ordered_body, ordered_face)?[0];
    let loop_use = ordered_body.loop_(outer)?.loopuse.unwrap();
    let order = loopuse::edgeuses(&ordered_body, loop_use, None, None)?;
    loopuse::set_edgeuse(&mut ordered_body, loop_use, Some(order[1]))?;
    let ordered = PreparedFaceQueries::new(&ordered_body, ordered_face, &handle_of)?;
    let (class, object) = ordered.face_point_classify(
        &kernel, Handle::Topology(EntityRef::Face(ordered_face)), Point2::new(5., 0.), 5.1)?;
    let Some(Handle::Topology(EntityRef::Vertex(vertex))) = object else { panic!("expected a vertex") };
    let index = ordered_ids.vertices.iter().position(|&id| id == vertex).unwrap();
    row("vertex-order", vec![f64::from(class), index as f64]);

    let (mut ray_body, ray_ids) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true)?;
    let edge_uses: Vec<_> = ray_body.edgeuses().iter().map(|(id, _)| id).collect();
    for id in edge_uses {
        ray_body.edgeuse_mut(id)?.uv_trim_curve = None;
    }
    let query = BrepQuery::of_brep(&ray_body);
    for (key, x, y, z, dz) in [
        ("ray-land", 4., 3., 2., -1.),
        ("ray-hole", 2., 3., 2., -1.),
        ("ray-rim", 1., 3., 2., -1.),
        ("ray-outside", 11., 4., 2., -1.),
        ("ray-return", 4., 3., -3., 1.),
    ] {
        let hit = query.first_face_hit(&kernel, &mut ray_body,
            Ray::new(Point3::new(x, y, z), Vec3::new(0., 0., dz))?)?;
        let values = if let Some(hit) = hit {
            let index = ray_ids.faces.iter().position(|&id| id == hit.face).unwrap();
            vec![index as f64, hit.distance, hit.point.x, hit.point.y, hit.point.z, hit.uv.x, hit.uv.y]
        } else { vec![] };
        row(key, values);
    }
    Ok(())
}

fn row(key: &str, values: Vec<f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
