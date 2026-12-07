// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the initial property caches and Fix_TolSizes in heal/heal_data/p2.rs.

use solidcore::{
    EntityRef, Kernel, Result, Vec3,
    curve::{curve::Curve, line::Line},
    geom::{extent1d::Extent1d, tol::{USE_DEFAULT, brep_model_size_estimate}},
    heal::{face_props::HealerOpType, heal_data::p2::HealData},
    primitive::api_primitives::create_box,
    topology::brep::{p3::new_brep, p5::create_wire_edge_from_curve},
};

fn main() -> Result<()> {
    for (name, dimensions) in [
        ("box", [2., 3., 4.]),
        ("small-box", [0.12, 0.24, 0.3]),
        ("large-box", [600., 900., 1200.]),
        ("loose-vertex", [1., 1., 1.]),
        ("lifted-edge", [1., 1., 1.]),
        ("edge-limit", [1., 1., 1.]),
        ("degenerate-edge", [1., 1., 1.]),
        ("wire", [2., 0., 0.]),
    ] {
        let mut k = Kernel::default();
        let mut b = if name == "wire" {
            let mut body = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
            let line = Line::create_line_segment(3, Vec3::ZERO, 2. * Vec3::X, None)?;
            create_wire_edge_from_curve(&mut k, &mut body, Curve::from(line), Extent1d::from_min_max(0., 1.))?;
            body
        } else {
            create_box(&mut k, Vec3::ZERO, dimensions[0], dimensions[1], dimensions[2])?
        };
        b.refresh_cached_topology();
        b.set_tolerance(1e-5);
        let (vertices, edges, faces) = (b.vertex_list().to_vec(), b.edge_list().to_vec(), b.face_list().to_vec());
        let baseline = if name == "small-box" { 3e-6 } else { 1e-5 };
        for &id in &vertices {
            b.vertex_mut(id)?.tolerance = baseline;
        }
        for &id in &edges {
            b.edge_mut(id)?.tolerance = baseline;
        }
        for &id in &faces {
            b.face_mut(id)?.tolerance = baseline;
        }
        if name == "box" {
            b.face_mut(faces[0])?.tolerance = 2e-4;
            b.face_mut(faces[1])?.tolerance = 1e-6;
            b.edge_mut(edges[0])?.tolerance = 3e-4;
            b.edge_mut(edges[1])?.tolerance = 2e-6;
            b.vertex_mut(vertices[0])?.tolerance = 4e-4;
            b.vertex_mut(vertices[1])?.tolerance = 3e-6;
        }
        if matches!(name, "loose-vertex" | "wire") {
            let id = vertices.iter().copied().find(|&v| b.vertex(v).unwrap().point == Vec3::ZERO).unwrap();
            b.vertex_mut(id)?.point = Vec3::new(0., 0., 0.004);
        }
        if matches!(name, "lifted-edge" | "edge-limit" | "degenerate-edge") {
            let edge = edges.iter().copied().find(|&id| {
                let e = b.edge(id).unwrap();
                let c = e.curve.as_ref().unwrap();
                let a = c.evaluate_point(&k, e.interval.min()).unwrap();
                let z = c.evaluate_point(&k, e.interval.max()).unwrap();
                (a == Vec3::ZERO && z == Vec3::X) || (a == Vec3::X && z == Vec3::ZERO)
            }).unwrap();
            let record = b.edge_mut(edge)?;
            let curve = record.curve.as_ref().unwrap();
            let a = curve.evaluate_point(&k, record.interval.min())?;
            let z = curve.evaluate_point(&k, record.interval.max())?;
            let shift = Vec3::new(0., 0., if name == "lifted-edge" { -0.004 } else { -0.0097 });
            let (start, end) = if name == "degenerate-edge" { (a, a + 1e-7 * (z - a)) } else { (a + shift, z + shift) };
            let moved = Curve::from(Line::from_points(start, end, 3));
            record.interval = moved.natural_interval();
            record.curve = Some(moved);
        }
        let mut data = HealData::<EntityRef>::with_targets(&vertices, &edges, &faces);
        data.cache_edge_props(&k, &mut b, HealerOpType::CacheEdgeprops)?;
        data.cache_vertex_props(&k, &mut b, HealerOpType::CacheVertexprops)?;
        data.cache_face_props_gaps(&k, &mut b, HealerOpType::CacheFacepropsGaps)?;

        emit(name, "findings", &[
            data.bad_edge_props_small_zone_tol_3d.len(), data.bad_edge_props_large_zone_tol_3d.len(),
            data.warn_edge_props_large_gap_3d.len(), data.bad_edge_props_degen_edges.len(), data.bad_edge_props_uncontained.len(),
            data.bad_vertex_props_small_zone_tol_3d.len(), data.bad_vertex_props_large_zone_tol_3d.len(),
            data.warn_vertex_props_large_gap_3d.len(), data.bad_face_props_small_zone_tol_3d.len(),
            data.bad_face_props_large_zone_tol_3d.len(),
        ]);
        emit(name, "lengths", &data.edge_len_3d_histogram);
        emit(name, "loop-gaps", &data.loop_gap_3d_histogram);
        emit(name, "edge-face-gaps", &data.edge_face_gap_3d_histogram);
        emit(name, "vertex-edge-gaps", &data.vert_edge_gap_3d_histogram);
        emit(name, "vertex-face-gaps", &data.vert_face_gap_3d_histogram);
        data.fix_tol_sizes(&mut k, &mut b, HealerOpType::FixTolsizes)?;
        let normalized_face = faces.iter().map(|&f| b.face(f).unwrap().tolerance).collect();
        let normalized_edge = edges.iter().map(|&e| b.edge(e).unwrap().tolerance).collect();
        let normalized_vertex = vertices.iter().map(|&v| b.vertex(v).unwrap().tolerance).collect();
        emit_zones(name, "face-zones", normalized_face);
        emit_zones(name, "edge-zones", normalized_edge);
        emit_zones(name, "vertex-zones", normalized_vertex);
        println!("{name}-stats\t{:.17e}\t{:.17e}\t{:.17e}\t{}\t{:.17e}\t{:.17e}",
            data.max_edge_length, data.non_degen_min_edge_length, data.avg_edge_length, data.non_degen_edge_cnt,
            brep_model_size_estimate(&k, &b), b.tolerance());
    }
    Ok(())
}

fn emit<T: std::fmt::Display>(case: &str, key: &str, values: &[T]) {
    print!("{case}-{key}");
    for value in values {
        print!("\t{value}");
    }
    println!();
}

fn emit_zones(case: &str, key: &str, mut values: Vec<f64>) {
    values.sort_by(f64::total_cmp);
    emit(case, key, &values);
}
