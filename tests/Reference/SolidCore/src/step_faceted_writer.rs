// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the faceted cube, open cube and split-shell tests in step-export/src/lib.rs.

use solidcore::{Kernel, math::Point3, primitive::api_primitives};
use solidcore_record::step::model::{Body, BodyKind, Bound, Curve, Edge, Face, Frame, Loop, Model, OrientedEdge, Shell, Surface, Vertex};
use solidcore_step::p21;
use std::{collections::BTreeMap, error::Error};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    for (name, delta) in [("cube", 0.), ("near", 0.5e-6), ("gap", 2e-6)] {
        let (points, faces) = cube(delta);
        emit(name, &model(points, faces))?;
    }
    let (points, faces) = cube(0.);
    let mut open = model(points.clone(), faces.clone());
    open.bodies[0].shells[0].faces.pop();
    emit("missing-face", &open)?;
    open.bodies[0].shells[0].closed = false;
    emit("open-flag", &open)?;

    let mut split = model(points, faces);
    let tail = split.bodies[0].shells[0].faces.split_off(3);
    split.bodies[0].shells.push(Shell { step_id: 2, closed: true, orientation: true, faces: tail });
    emit("split", &split)?;

    let collapsed = model(vec![[0., 0., 0.], [0.5e-6, 0., 0.], [1., 0., 0.]], vec![vec![(true, true, vec![0, 1, 2])]]);
    emit("collapsed", &collapsed)?;

    let points = vec![[0., 0., 0.], [4., 0., 0.], [4., 4., 0.], [0., 4., 0.],
        [1., 1., 0.], [2., 1., 0.], [2., 2., 0.], [1., 2., 0.]];
    let hole = model(points, vec![vec![(true, true, vec![0, 1, 2, 3]), (false, false, vec![4, 5, 6, 7])]]);
    emit("hole", &hole)?;

    let mut kernel = Kernel::default();
    let box_body = api_primitives::create_box(&mut kernel, Point3::new(0., 0., 0.), 2., 2., 2.)?;
    emit("brep", &step_export::brep_to_model(&box_body)?)?;

    let (points, quads) = cube(0.);
    let triangles = quads.iter().flat_map(|face| {
        let vertices = &face[0].2;
        [vec![(true, true, vec![vertices[0], vertices[1], vertices[2]])],
         vec![(true, true, vec![vertices[0], vertices[2], vertices[3]])]]
    }).collect();
    emit("triangles", &model(points, triangles))?;
    Ok(())
}

type Bounds = Vec<Vec<(bool, bool, Vec<usize>)>>;

fn cube(delta: f64) -> (Vec<[f64; 3]>, Bounds) {
    let corners = [[0., 0., 0.], [2., 0., 0.], [2., 2., 0.], [0., 2., 0.],
        [0., 0., 2.], [2., 0., 2.], [2., 2., 2.], [0., 2., 2.]];
    let order = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
    let mut seen = [false; 8];
    let mut points = Vec::new();
    let mut bounds = Vec::new();
    for face in order {
        let mut indices = Vec::new();
        for corner in face {
            let mut point = corners[corner];
            if seen[corner] {
                point[0] -= delta;
            }
            seen[corner] = true;
            indices.push(points.len());
            points.push(point);
        }
        bounds.push(vec![(true, true, indices)]);
    }
    if delta == 0.5e-6 {
        bounds[0][0].2.insert(1, points.len());
        points.push([-0.25e-6, 0., 0.]);
        bounds[0][0].2.push(0);
    }
    (points, bounds)
}

fn model(points: Vec<[f64; 3]>, bounds: Bounds) -> Model {
    let vertices = points.into_iter().enumerate().map(|(i, point)| Vertex { step_id: i as u64 + 1, point }).collect::<Vec<_>>();
    let mut edges = Vec::new();
    let faces: Vec<_> = bounds.into_iter().enumerate().map(|(i, bounds)| {
        let loops = bounds.into_iter().map(|(outer, orientation, vertices)| {
            let uses = vertices.iter().zip(vertices.iter().cycle().skip(1)).map(|(&start, &end)| {
                let edge = edges.len();
                edges.push(Edge { step_id: edge as u64 + 1, start, end, same_sense: true, t_start: 0., t_end: 1.,
                    curve: Curve::Line { origin: [0.; 3], dir: [1., 0., 0.], magnitude: 1. } });
                OrientedEdge { edge, forward: true }
            }).collect();
            Loop { outer, orientation, bound: Bound::Edges(uses) }
        }).collect();
        Face { step_id: i as u64 + 1, loops, same_sense: true, surface: Surface::Plane { frame: Frame {
            origin: [0.; 3], x: [1., 0., 0.], y: [0., 1., 0.], z: [0., 0., 1.] } } }
    }).collect();
    let shell = Shell { step_id: 1, closed: true, orientation: true, faces: (0..faces.len()).collect() };
    let body = Body { step_id: 1, name: Some("faceted".into()), kind: BodyKind::ManifoldSolid, unit_mm: 1., uncertainty_mm: None,
        shells: vec![shell], faces, edges, vertices };
    Model { header: Default::default(), schemas: vec![], bodies: vec![body], skipped: vec![], diagnostics: vec![],
        assembly_instances: 0, pcurves: Default::default(), file_pcurves: Default::default() }
}

fn emit(key: &str, model: &Model) -> Result<(), Box<dyn Error>> {
    let strict = step_export::write_faceted(model).ok();
    let open = step_export::write_faceted_display(model).ok();
    let mut values = vec![usize::from(strict.is_some()), usize::from(open.is_some()), usize::from(strict.is_some() && strict == open)];
    if let Some(text) = open {
        let parsed = p21::parse(&text)?;
        let imported = step_export::import(text.as_bytes(), &Default::default())?;
        let body = &imported.bodies[0];
        let mut uses = BTreeMap::new();
        for face in &body.faces {
            for bound in &face.loops {
                if let Bound::Edges(edges) = &bound.bound {
                    for occurrence in edges {
                        *uses.entry(occurrence.edge).or_insert(0) += 1;
                    }
                }
            }
        }
        let holes = parsed.entities.values().filter(|entity| entity.name() == "FACE_BOUND").count();
        let reversed = parsed.entities.values().filter(|entity| matches!(entity.name(), "FACE_BOUND" | "FACE_OUTER_BOUND") &&
            entity.params()[2].as_enum().is_some_and(|flag| flag == "F")).count();
        values.extend([usize::from(body.kind == BodyKind::Faceted), body.shells.len(), body.faces.len(), body.vertices.len(),
            body.edges.len(), uses.values().filter(|&&n| n == 1).count(), uses.values().filter(|&&n| n == 2).count(), holes, reversed]);
    }
    print!("faceted-output-{key}");
    for value in values {
        print!("\t{value}");
    }
    println!();
    Ok(())
}
