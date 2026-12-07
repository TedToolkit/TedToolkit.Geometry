// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the initial vertex voxel scan and topology passes in heal/heal_data/p2.rs and p3.rs.

use solidcore::{
    EntityRef, Kernel, Result, Vec3,
    curve::{curve::Curve, line::Line},
    heal::{face_props::HealerOpType, heal_data::p2::HealData},
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface_n_lib::p2::OrientType, crv_basic::Curve as Nurb, math::CPoint},
    primitive::api_trim_ops::create_planar_faces,
    topology::{Brep, Edge, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, Region, Shell, Vertex, VertexId,
        Vertexuse, VertexuseId, VertexuseOwner, edge,
        brep::p1,
        shell::{ShellMembers, ShellType}},
};

const SMALL: f64 = 0.000_1;
const SHORT: f64 = 0.000_000_1;

fn main() -> Result<()> {
    for case in ["cluster", "strict", "cell-boundary", "diagonal-boundary", "wire-join", "wire-retrim", "point-wire", "disjoint-pairs"] {
        let (points, wires): (&[(f64, f64, f64)], &[&[[usize; 2]]]) = match case {
            "cluster" => (&[(0.,0.,SMALL), (0.000_02,0.,SMALL), (0.000_03,0.,SMALL), (0.01,0.,SMALL)], &[]),
            "strict" => (&[(0.,0.,SMALL), (2.*SMALL,0.,SMALL), (1.,0.,SMALL)], &[]),
            "cell-boundary" => (&[(0.,0.,SMALL), (2.999_9,0.,0.000_15), (3.000_1,0.,0.000_15), (12.,0.,SMALL)], &[]),
            "diagonal-boundary" => (&[(0.,0.,SMALL), (2.999_9,2.999_9,0.000_15), (3.000_1,3.000_1,0.000_15),
                (12.,12.,SMALL)], &[]),
            "wire-join" => (&[(0.,0.,0.000_3), (-1.,0.,SMALL), (0.000_2,0.,0.000_3), (1.,0.,SMALL)],
                &[&[[0,1]], &[[2,3]]]),
            "wire-retrim" => (&[(0.000_2,0.,0.000_3), (-1.,0.,SMALL), (0.,0.,0.000_3), (1.,0.,SMALL)],
                &[&[[0,1]], &[[2,3]]]),
            "point-wire" => (&[(0.,0.,0.000_3), (0.000_2,0.,0.000_3), (1.,0.,SMALL)], &[&[[1,2]]]),
            "disjoint-pairs" => (&[(0.,0.,SMALL), (0.000_02,0.,SMALL), (0.000_03,0.,SMALL),
                (1.,0.,SMALL), (1.000_02,0.,SMALL)], &[]),
            _ => unreachable!(),
        };
        let (mut body, vertices, edges) = fixture(points, wires)?;
        let mut k = Kernel::default();
        let mut data = HealData::<EntityRef>::with_targets(&vertices, &edges, &[]);
        data.cache_vertex_props(&k, &mut body, HealerOpType::CacheVertexprops)?;
        data.cache_coin_vertices(&k, &body, HealerOpType::CacheCoinVertices)?;
        let pairs: Vec<_> = data.bad_vertex_props_coin_vertices.base.prob_array.iter().map(|&id| {
            let vertex = data.vertex_props.get(id).unwrap().vertex.unwrap();
            vertices.iter().position(|&v| v == vertex).unwrap()
        }).collect();
        emit(case, "pairs", pairs);
        emit(case, "histogram", data.vert_vert_gap_3d_histogram.iter().copied());
        data.fix_coin_vertices(&mut k, &mut body, HealerOpType::FixCoinVertices)?;
        read_body(case, &body, &vertices, &edges)?;
    }
    for case in ["short-chain", "single-terminal", "closed-wire"] {
        let (points, wires): (&[(f64, f64, f64)], &[&[[usize; 2]]]) = match case {
            "short-chain" => (&[(0.,0.,SMALL), (SHORT,0.,2.*SMALL), (2.*SHORT,0.,3.*SMALL), (1.,0.,SMALL)],
                &[&[[0,1], [1,2], [2,3]]]),
            "single-terminal" => (&[(0.,0.,SMALL), (SHORT,0.,SMALL)], &[&[[0,1]]]),
            "closed-wire" => (&[(0.,0.,SMALL)], &[&[[0,0]]]),
            _ => unreachable!(),
        };
        let (mut body, vertices, edges) = fixture(points, wires)?;
        let mut k = Kernel::default();
        let mut data = HealData::<EntityRef>::with_targets(&vertices, &edges, &[]);
        data.cache_edge_props(&k, &mut body, HealerOpType::CacheEdgeprops)?;
        let candidates: Vec<_> = data.bad_edge_props_degen_edges.prob_array.iter().map(|&id| {
            let edge = data.edge_props.get(id).unwrap().edge.unwrap();
            edges.iter().position(|&e| e == edge).unwrap()
        }).collect();
        emit(case, "candidates", candidates);
        let result = data.fix_degen_edges(&mut k, &mut body, HealerOpType::FixDegenEdges);
        let status = match result {
            Ok(()) => 0,
            Err(error) if format!("{error:?}").contains("WireEndSqueezed") => 1,
            Err(error) => return Err(error),
        };
        let live = p1::edges(&body, None)?;
        let mut outcome = vec![status, live.len(), p1::vertices(&body, None)?.len()];
        for (index, &edge) in edges.iter().enumerate() {
            if live.contains(&edge) {
                outcome.push(index);
            }
        }
        emit(case, "result", outcome);
        read_body(case, &body, &vertices, &edges)?;
    }
    for case in ["lamina-short", "lamina-long"] {
        read_lamina(case)?;
    }
    Ok(())
}

fn read_lamina(case: &str) -> Result<()> {
    let points = [Vec3::ZERO, Vec3::new(0.000_55, 0., 0.), Vec3::X, Vec3::new(1.,1.,0.), Vec3::Y];
    let mut curves: Vec<_> = points.iter().enumerate().map(|(i, &start)| {
        Curve::from(Line::from_points(start, points[(i + 1) % points.len()], 3))
    }).collect();
    if case == "lamina-long" {
        let poles = vec![CPoint::new(0.,0.,0.,1.), CPoint::new(0.000_275,-0.5,0.,1.),
            CPoint::new(0.000_55,0.,0.,1.)];
        curves[0] = Curve::from(BSplineCurve::from_nurb(Nurb::new(poles, 2, vec![0.,0.,0.,1.,1.,1.])?, 3, false));
    }
    let mut k = Kernel::default();
    let mut body = create_planar_faces(&mut k, &curves)?;
    let mut vertices = p1::vertices(&body, None)?;
    vertices.sort_by(|&a, &b| {
        let a = body.vertex(a).unwrap().point;
        let b = body.vertex(b).unwrap().point;
        a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y))
    });
    let edges = p1::edges(&body, None)?;
    let faces = p1::faces(&body, None)?;
    for &id in &vertices {
        let v = body.vertex_mut(id)?;
        v.tolerance = if v.point.y.abs() < SMALL && v.point.x.abs() < 0.001 { 0.000_3 } else { 1e-5 };
    }
    let mut data = HealData::<EntityRef>::with_targets(&vertices, &edges, &faces);
    data.cache_vertex_props(&k, &mut body, HealerOpType::CacheVertexprops)?;
    data.cache_coin_vertices(&k, &body, HealerOpType::CacheCoinVertices)?;
    assert_eq!(data.bad_vertex_props_coin_vertices.orig_coin_pair_cnt, 1);
    data.fix_coin_vertices(&mut k, &mut body, HealerOpType::FixCoinVertices)?;
    let edges = p1::edges(&body, None)?;
    let closed = edges.iter().filter(|&&id| {
        let (a, b) = edge::start_end_vertices(&body, id).unwrap();
        a == b
    }).count();
    let joint = vertices.iter().filter_map(|&id| body.vertex(id).ok()).find(|v| v.tolerance > 0.001).unwrap();
    emit(case, "result", [edges.len() as f64, p1::vertices(&body, None)?.len() as f64, closed as f64,
        joint.point.x, joint.tolerance]);
    Ok(())
}

fn read_body(case: &str, body: &Brep, vertices: &[VertexId], edges: &[EdgeId]) -> Result<()> {
    let mut report = Vec::new();
    for (index, &id) in vertices.iter().enumerate() {
        if let Ok(v) = body.vertex(id) {
            report.extend([index as f64, v.point.x, v.point.y, v.point.z, v.tolerance]);
        }
    }
    emit(case, "vertices", report);
    let mut report = Vec::new();
    for (index, &id) in edges.iter().enumerate() {
        if let Ok(edge) = body.edge(id) {
            let (start, end) = edge::start_end_vertices(body, id)?;
            let ids = [start, end].map(|vertex| vertices.iter().position(|&id| Some(id) == vertex).unwrap());
            report.extend([index as f64, ids[0] as f64, ids[1] as f64, edge.interval.min(), edge.interval.max()]);
        }
    }
    emit(case, "intervals", report);
    Ok(())
}

fn fixture(points: &[(f64, f64, f64)], wires: &[&[[usize; 2]]]) -> Result<(Brep, Vec<VertexId>, Vec<EdgeId>)> {
    let mut body = Brep::new();
    let region = body.add_region_record(Region { in_brep: true, ..Region::default() })?;
    body.set_infinite_region_record(Some(region));
    let mut vertices = Vec::new();
    for &(x, y, tolerance) in points {
        vertices.push(body.add_vertex_record(Vertex { point: Vec3::new(x, y, 0.), tolerance, ..Vertex::default() })?);
    }
    let mut edges = Vec::new();
    let mut next_use = 0;
    for &links in wires {
        let shell = body.add_shell_record(Shell {
            region: Some(region), shell_type: ShellType::Wire,
            members: ShellMembers::Edgeuse(EdgeuseId::from_index((2 * edges.len()) as u32)),
            ..Shell::default()
        })?;
        body.region_mut(region)?.shells.push(shell);
        for &[a, b] in links {
            let endpoints = [vertices[a], vertices[b]];
            let start = body.vertex(endpoints[0])?.point;
            let end = if a == b { start + SHORT * Vec3::X } else { body.vertex(endpoints[1])?.point };
            let spatial = Curve::from(Line::create_line_segment(3, start, end, None)?);
            let uses = [EdgeuseId::from_index(next_use), EdgeuseId::from_index(next_use + 1)];
            let edge = body.add_edge_record(Edge {
                vertices: endpoints, edgeuses: uses.to_vec(), interval: spatial.natural_interval(),
                tolerance: SMALL, curve: Some(spatial),
            })?;
            edges.push(edge);
            for (j, vertex) in endpoints.into_iter().enumerate() {
                body.add_edgeuse_record(Edgeuse {
                    edge: Some(edge), owner: EdgeuseOwner::Shell(Some(shell)),
                    vertexuse: Some(VertexuseId::from_index(next_use)),
                    orientation: if j == 0 { OrientType::Same } else { OrientType::Opposite },
                    ..Edgeuse::default()
                })?;
                let use_id = body.add_vertexuse_record(Vertexuse {
                    vertex: Some(vertex), owner: VertexuseOwner::Edgeuse(Some(uses[j])), ..Vertexuse::default()
                })?;
                body.vertex_mut(vertex)?.vertexuses.push(use_id);
                next_use += 1;
            }
        }
    }
    for &vertex in &vertices {
        if body.vertex(vertex)?.vertexuses.is_empty() {
            let shell = body.add_shell_record(Shell {
                region: Some(region), shell_type: ShellType::Vertex,
                members: ShellMembers::Vertexuse(VertexuseId::from_index(next_use)), ..Shell::default()
            })?;
            body.region_mut(region)?.shells.push(shell);
            let use_id = body.add_vertexuse_record(Vertexuse {
                vertex: Some(vertex), owner: VertexuseOwner::Shell(Some(shell)), ..Vertexuse::default()
            })?;
            body.vertex_mut(vertex)?.vertexuses.push(use_id);
            next_use += 1;
        }
    }
    Ok((body, vertices, edges))
}

fn emit<T: std::fmt::Display>(case: &str, key: &str, values: impl IntoIterator<Item = T>) {
    print!("{case}-{key}");
    for value in values { print!("\t{value}"); }
    println!();
}
