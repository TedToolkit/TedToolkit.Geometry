// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the stepped-box contraction regressions from solidcore-ops/tests/heal.rs.

use std::collections::HashMap;
use std::error::Error;
use solidcore::Kernel;
use solidcore::heal::tolerance_defects::{Healed, Refusal, collapse_short_edge, collapse_short_edges, squeeze_targets};
use solidcore::topology::brep::{p1, p3::edit_brep};
use solidcore::topology::{Brep, edge, vertex};
use solidcore_record::brep::{
    Brep as Record, Curve, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace,
    Region, Shell, Surface, Vertex,
};

pub fn run() -> Result<(), Box<dyn Error>> {
    let tolerances = Tols { body: 1e-5, edge: 1e-3, vertex: 1e-3 };
    let mut kernel = Kernel::default();
    for (case, step) in [("hair", 3e-4), ("below", 0.999e-3), ("above", 1.001e-3)] {
        let record = hair_step_box(step, tolerances);
        println!("{case}-record\t{}", serde_json::to_string(&record)?);
        let index = record.edges.iter().position(|edge| {
            let [a, b] = edge.vertices.map(|v| record.vertices[v as usize].point);
            a[0] == 0. && b[0] == 0. && a[1] == 5. && b[1] == 5.
        }).ok_or("Missing left riser edge")?;
        let (mut body, order) = load_fixture(&mut kernel, &record)?;
        let result = edit_brep(&mut kernel, &mut body, |k, b, scope| {
            collapse_short_edge(k, b, scope.env, order.edges[index], None)
        })?;
        let (reason, bound, moved, neighbors, gap, survivor, removed) = match result {
            Ok(repair) => (0, repair.bound, repair.moved, repair.re_ended.len(),
                repair.re_ended.iter().map(|(_, gap)| *gap).fold(0., f64::max),
                order.vertices.iter().position(|&id| id == repair.survivor).ok_or("Missing survivor")? as i32,
                order.vertices.iter().position(|&id| id == repair.removed).ok_or("Missing removed vertex")? as i32),
            Err(Refusal::NeighbourOffFace(_, _, Some(gap))) => (1, gap, 0., 0, 0., -1, -1),
            Err(other) => return Err(format!("Unexpected {case} refusal {other:?}").into()),
        };
        let row = if case == "hair" { "single" } else { case };
        println!("{row}\t{index}\t{reason}\t{bound:.17e}\t{moved:.17e}\t{neighbors}\t{gap:.17e}\t{survivor}\t{removed}\t{}\t{}\t{}",
            p1::edges(&body, None)?.len(), p1::vertices(&body, None)?.len(), p1::faces(&body, None)?.len());
        if case != "hair" {
            continue;
        }

        let (mut body, _) = load_fixture(&mut kernel, &record)?;
        let targets = squeeze_targets(&kernel, &body)?;
        let healed = edit_brep(&mut kernel, &mut body, |k, b, scope| {
            let mut healed = Healed::default();
            collapse_short_edges(k, b, scope.env, &targets, &mut healed)?;
            Ok(healed)
        })?;
        println!("batch\t{}\t{}\t{}\t{}\t{}\t{}\t{:.17e}\t{:.17e}",
            targets.len(), healed.squeezed.len(), healed.refused_edges.len(),
            p1::edges(&body, None)?.len(), p1::vertices(&body, None)?.len(), p1::faces(&body, None)?.len(),
            healed.squeezed.iter().map(|repair| repair.bound).fold(0., f64::max),
            healed.squeezed.iter().map(|repair| repair.moved).fold(0., f64::max));

        let (mut body, order) = load_fixture(&mut kernel, &record)?;
        let result = edit_brep(&mut kernel, &mut body, |k, b, scope| {
            collapse_short_edge(k, b, scope.env, order.edges[0], None)
        })?;
        let Err(Refusal::TooLong(bound)) = result else { return Err("Expected a long edge".into()); };
        println!("long\t{bound:.17e}");
    }
    Ok(())
}

pub(crate) fn load_fixture(kernel: &mut Kernel, record: &Record)
    -> Result<(Brep, solidcore_convert::brep::Order), Box<dyn Error>>
{
    let (mut body, order) = solidcore_convert::brep::to_kernel(kernel, record, true)?;
    // TedToolkit stores explicit entity tolerances as distances. Match those distances at the kernel boundary.
    for (&id, value) in order.edges.iter().zip(&record.edges) {
        edge::set_tolerance(&mut body, id, value.tolerance, false, false)?;
    }
    for (&id, value) in order.vertices.iter().zip(&record.vertices) {
        vertex::set_tolerance(&mut body, id, value.tolerance, false, false)?;
    }
    Ok((body, order))
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn unit(a: [f64; 3]) -> [f64; 3] {
    let n = dot(a, a).sqrt();
    [a[0] / n, a[1] / n, a[2] / n]
}

/// Tolerances of a synthetic body: the body's, every edge's and every vertex's.
#[derive(Clone, Copy)]
pub(crate) struct Tols {
    pub body: f64,
    pub edge: f64,
    pub vertex: f64,
}

/// A closed polyhedron record from its corner points and its faces, each a cycle of corner
/// indices counter-clockwise seen from outside: planar faces (each on the plane through its
/// first corner, its second and its last), straight edges and straight pcurves.
pub(crate) fn polyhedron(corners: &[[f64; 3]], cycles: &[&[usize]], tols: Tols) -> Record {
    let mut edge_of: HashMap<(usize, usize), u32> = HashMap::new();
    let mut ends: Vec<(usize, usize)> = Vec::new();
    let mut uses: Vec<Vec<EdgeUseRef>> = Vec::new();
    let mut faces = Vec::new();
    for (fi, cycle) in cycles.iter().enumerate() {
        let o = corners[cycle[0]];
        let x = unit(sub(corners[cycle[1]], o));
        let z = unit(cross(x, sub(corners[cycle[cycle.len() - 1]], o)));
        let y = cross(z, x);
        let uv = |p: [f64; 3]| [dot(sub(p, o), x), dot(sub(p, o), y)];
        let mut edges = Vec::new();
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for k in 0..cycle.len() {
            let (a, b) = (cycle[k], cycle[(k + 1) % cycle.len()]);
            let (e, forward) = match edge_of.get(&(b, a)) {
                Some(&e) => (e, false),
                None => {
                    let e = ends.len() as u32;
                    edge_of.insert((a, b), e);
                    ends.push((a, b));
                    uses.push(Vec::new());
                    (e, true)
                }
            };
            uses[e as usize].push(EdgeUseRef {
                face: fi as u32,
                r#loop: 0,
                position: k as u32,
                upper: !forward,
            });
            let (s, t) = ends[e as usize];
            for p in [uv(corners[s]), uv(corners[t])] {
                for i in 0..2 {
                    lo[i] = lo[i].min(p[i]);
                    hi[i] = hi[i].max(p[i]);
                }
            }
            edges.push(OrientedEdge {
                edge: e,
                forward,
                pcurve: Curve2::Spline {
                    knots: vec![0.0, 0.0, 1.0, 1.0],
                    points: vec![uv(corners[s]), uv(corners[t])],
                },
            });
        }
        faces.push(Face {
            nurbs: None,
            surface: Surface::Plane {
                origin: o,
                u_axis: x,
                v_axis: y,
            },
            domain: [[lo[0], hi[0]], [lo[1], hi[1]]],
            loops: vec![Loop::Edges { edges }],
        });
    }
    // Vertices in first appearance along the edges.
    let mut vertex_of: HashMap<usize, u32> = HashMap::new();
    let mut vertices = Vec::new();
    let mut number = |c: usize, vertices: &mut Vec<Vertex>| {
        *vertex_of.entry(c).or_insert_with(|| {
            vertices.push(Vertex {
                point: corners[c],
                tolerance: tols.vertex,
            });
            vertices.len() as u32 - 1
        })
    };
    let edges = ends
        .iter()
        .zip(uses)
        .map(|(&(s, t), uses)| {
            let vs = [number(s, &mut vertices), number(t, &mut vertices)];
            Edge {
                nurbs: None,
                curve: Curve::Line {
                    start: corners[s],
                    end: corners[t],
                },
                interval: [0.0, 1.0],
                vertices: vs,
                tolerance: tols.edge,
                uses,
            }
        })
        .collect();
    Record {
        version: solidcore_record::brep::VERSION,
        tolerance: tols.body,
        regions: vec![
            Region {
                shells: vec![0],
                void: false,
            },
            Region {
                shells: vec![0],
                void: false,
            },
        ],
        shells: vec![Shell::Faces {
            faces: (0..cycles.len() as u32)
                .map(|face| OrientedFace {
                    face,
                    forward: true,
                })
                .collect(),
            wires: vec![],
        }],
        faces,
        edges,
        vertices,
    }
}

/// A 10 mm box whose top steps up by `step` along y = 5: the top's back half is `step` higher
/// than its front half, and a riser strip 10 long and `step` high joins them. With `step` under
/// the edge tolerance the riser is a sliver whose two long sides lie within tolerance of each
/// other, and its two end edges (on the side faces) are shorter than their tolerance.
pub(crate) fn hair_step_box(step: f64, tols: Tols) -> Record {
    let h = 10.0 + step;
    let corners = [
        [0.0, 0.0, 0.0],
        [10.0, 0.0, 0.0],
        [10.0, 10.0, 0.0],
        [0.0, 10.0, 0.0],
        [0.0, 0.0, 10.0],
        [10.0, 0.0, 10.0],
        [10.0, 5.0, 10.0],
        [0.0, 5.0, 10.0],
        [0.0, 5.0, h],
        [10.0, 5.0, h],
        [10.0, 10.0, h],
        [0.0, 10.0, h],
    ];
    let cycles: [&[usize]; 8] = [
        &[0, 3, 2, 1],        // bottom
        &[4, 5, 6, 7],        // front half of the top
        &[7, 6, 9, 8],        // riser
        &[8, 9, 10, 11],      // back half of the top
        &[0, 1, 5, 4],        // front
        &[2, 3, 11, 10],      // back
        &[1, 2, 10, 9, 6, 5], // right
        &[0, 4, 7, 8, 11, 3], // left
    ];
    polyhedron(&corners, &cycles, tols)
}

pub(crate) fn contraction_probe() -> Record {
    hair_step_box(3e-4, Tols { body: 1e-5, edge: 1e-3, vertex: 1e-3 })
}
