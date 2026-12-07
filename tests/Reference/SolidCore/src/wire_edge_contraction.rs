// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Builds wire shells as in topology/brep/p3.rs::test_support::wire_chain.

use solidcore::curve::{curve::Curve, line::Line};
use solidcore::heal::tolerance_defects::{Refusal, collapse_short_edge, short_edge_bound, squeeze_targets};
use solidcore::math::Vec3;
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::topology::brep::{p1, p3::{edit_brep, squeeze_edge}};
use solidcore::topology::shell::{ShellMembers, ShellType};
use solidcore::topology::{
    Brep, Edge, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, Region, Shell, ShellId,
    Vertex, Vertexuse, VertexuseId, VertexuseOwner, vertex,
};
use solidcore::Kernel;
use std::collections::BTreeSet;
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let (mut probe, _, probe_edges) = make_wire("head-middle")?;
    // The tolerance wrapper remakes UV trims after the topology edit, which wire edges lack.
    let original = edit_brep(&mut k, &mut probe, |k, b, scope| {
        collapse_short_edge(k, b, scope.env, probe_edges[0], None)
    });
    let Err(error) = original else { return Err("Expected the pinned missing-face-use error".into()); };
    if !format!("{error:?}").contains("the edge use's face use") {
        return Err(error.into());
    }
    println!("wire-trim-error\t1");
    for case in ["head-middle", "head-end", "nonhead-end", "single", "cluster", "parallel"] {
        let (mut body, shell, edges) = make_wire(case)?;
        let (status, squeezed, reended, bound) = if case == "parallel" {
            let result = edit_brep(&mut k, &mut body, |k, b, scope| {
                collapse_short_edge(k, b, scope.env, edges[0], None)
            });
            match result {
                Ok(Err(Refusal::Parallel(_))) => (2, 0, 0, 0.),
                unexpected => return Err(format!("{case}: {unexpected:?}").into()),
            }
        } else {
            read_topology_squeezes(&mut k, &mut body, &edges, case)?
        };
        let ShellMembers::Edgeuse(head) = body.shell(shell)?.members else {
            return Err("Missing wire shell head".into());
        };
        let head_edge = body.edgeuse(head)?.edge.ok_or("Missing head edge")?;
        let head_source = edges.iter().position(|&id| id == head_edge).ok_or("Unknown head edge")?;
        println!("{case}\t{status}\t{squeezed}\t{reended}\t{bound:.17e}\t{}\t{}\t{head_source}",
            p1::edges(&body, None)?.len(), p1::vertices(&body, None)?.len());
    }
    Ok(())
}

fn read_topology_squeezes(k: &mut Kernel, body: &mut Brep, edges: &[EdgeId], case: &str)
    -> Result<(u32, usize, usize, f64), Box<dyn Error>>
{
    let count = if case == "cluster" { 2 } else { 1 };
    let endpoints = body.edge(edges[0])?.vertices;
    let survivor = endpoints[usize::from(matches!(case, "head-end" | "nonhead-end"))];
    let target = if case == "cluster" {
        squeeze_targets(k, body)?.into_iter().find(|&(id, _)| id == survivor).map(|(_, point)| point)
    } else {
        None
    };
    let mut reended = 0;
    let mut bound = 0.0_f64;
    for &edge in &edges[..count] {
        let [a, b] = body.edge(edge)?.vertices;
        let neighbors: BTreeSet<_> = vertex::edges(body, a, None)?.into_iter()
            .chain(vertex::edges(body, b, None)?).filter(|&other| other != edge).collect();
        let distance = short_edge_bound(body, edge, target)?.map_err(|error| format!("{case}: {error:?}"))?;
        let result = edit_brep(k, body, |k, b, scope| squeeze_edge(k, b, scope.env, edge, survivor));
        match result {
            Ok(()) => {
                bound = bound.max(distance);
                reended += neighbors.len();
            }
            Err(error) if format!("{error:?}").contains("WireEndSqueezed") => return Ok((1, 0, 0, 0.)),
            Err(error) => return Err(error.into()),
        }
        if let Some(point) = target {
            body.vertex_mut(survivor)?.point = point;
        }
    }
    Ok((0, count, reended, bound))
}

fn make_wire(case: &str) -> Result<(Brep, ShellId, Vec<EdgeId>), Box<dyn Error>> {
    let (positions, links, head): (&[f64], &[[usize; 2]], u32) = match case {
        "head-middle" => (&[0., 0.0003, 1., -1.], &[[0, 1], [0, 3], [1, 2]], 0),
        "head-end" => (&[0., 0.0003, 1.], &[[0, 1], [1, 2]], 0),
        "nonhead-end" => (&[0., 0.0003, 1.], &[[0, 1], [1, 2]], 1),
        "single" => (&[0., 0.0003], &[[0, 1]], 0),
        "cluster" => (&[0., 0.0002, 0.0004, 1.], &[[0, 1], [1, 2], [2, 3]], 0),
        "parallel" => (&[0., 0.0003], &[[0, 1], [1, 0]], 0),
        _ => return Err("Unknown wire case".into()),
    };
    let mut body = Brep::new();
    let region = body.add_region_record(Region { in_brep: true, ..Region::default() })?;
    body.set_infinite_region_record(Some(region));
    let shell = body.add_shell_record(Shell {
        region: Some(region),
        shell_type: ShellType::Wire,
        members: ShellMembers::Edgeuse(EdgeuseId::from_index(2 * head)),
        ..Shell::default()
    })?;
    body.region_mut(region)?.shells.push(shell);
    let mut vertices = Vec::new();
    for (i, &x) in positions.iter().enumerate() {
        let tolerance = if i == 0 && matches!(case, "head-end" | "nonhead-end") { 5e-4 } else { 1e-3 };
        vertices.push(body.add_vertex_record(Vertex { point: Vec3::new(x, 0., 0.), tolerance, ..Vertex::default() })?);
    }
    let mut edges = Vec::new();
    for (i, &[a, b]) in links.iter().enumerate() {
        let endpoints = [vertices[a], vertices[b]];
        let curve = Curve::from(Line::from_points(body.vertex(endpoints[0])?.point, body.vertex(endpoints[1])?.point, 3));
        let interval = curve.natural_interval();
        let uses = [EdgeuseId::from_index(2 * i as u32), EdgeuseId::from_index(2 * i as u32 + 1)];
        let edge = body.add_edge_record(Edge {
            vertices: endpoints, edgeuses: uses.to_vec(), interval, tolerance: 1e-3, curve: Some(curve),
        })?;
        edges.push(edge);
        for (j, vertex) in endpoints.into_iter().enumerate() {
            let eu = body.add_edgeuse_record(Edgeuse {
                edge: Some(edge), owner: EdgeuseOwner::Shell(Some(shell)),
                vertexuse: Some(VertexuseId::from_index((2 * i + j) as u32)),
                orientation: if j == 0 { OrientType::Same } else { OrientType::Opposite },
                ..Edgeuse::default()
            })?;
            let vu = body.add_vertexuse_record(Vertexuse {
                vertex: Some(vertex), owner: VertexuseOwner::Edgeuse(Some(eu)), ..Vertexuse::default()
            })?;
            body.vertex_mut(vertex)?.vertexuses.push(vu);
        }
    }
    Ok((body, shell, edges))
}
