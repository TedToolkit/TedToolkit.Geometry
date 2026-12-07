// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures periodic edge-use blends and closed profile offset boundary cases.

use std::{collections::BTreeSet, error::Error};
use solidcore::{
    Brep, Kernel, Vec3,
    curve::{curve::Curve, line::Line},
    geom::vector2d::Vec2,
    primitive::api_primitives::{create_cylinder, create_offset_profile},
    topology::{
        EdgeId, EdgeuseId,
        brep::p1::{create_edge_edge_blend, edges, faces},
        edge::edgeuses,
        edgeuse::p3::{BinormalOptions, evaluate_binormal},
    },
    surface::surface::p2::DerivSurfDefinition,
};
use solidcore_ops::Body;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    k.fixes.keep_exact_pcurves = true;
    let mut first = create_cylinder(&mut k, Vec3::ZERO, 1., 2.)?;
    let mut second = create_cylinder(&mut k, Vec3::new(1., 3., 0.), 1., 2.)?;
    let a = seam(&k, &first, 1., 0.)?;
    let b = seam(&k, &second, 2., 3.)?;
    let uses_a = inward_uses(&k, &mut first, a)?;
    let uses_b = inward_uses(&k, &mut second, b)?;
    for (sign, occurrence) in uses_a {
        let mut definition = DerivSurfDefinition::default();
        let surface = create_edge_edge_blend(&k, 1, &mut first, Some(occurrence), Some(&mut second),
            Some(uses_b[0].1), 1, Some(&mut definition))?;
        let bounds = surface.natural_uv_domain_if_built();
        let mut data = Vec::new();
        for (u, v) in [(0., 0.), (0.37, 0.2), (0.5, 0.5), (0.79, 0.85), (1., 1.)] {
            let p = surface.evaluate_point(&k, bounds.evaluate(u, v))?;
            data.extend([p.x, p.y, p.z]);
        }
        for v in [0., 1.] {
            let derivatives = surface.evaluate_directional_derivs(&k, bounds.evaluate(0.37, v), Vec2::new(0., 1.), 1, true, true)?;
            let d = derivatives[1];
            data.extend([d.x, d.y, d.z]);
        }
        print_row(if sign < 0 { "seam-inward-negative" } else { "seam-inward-positive" }, data);
    }

    let rect = polygon(&[[0., 0.], [8., 0.], [8., 6.], [0., 6.]]);
    let neck = polygon(&[[0., 0.], [4., 0.], [4., 1.5], [8., 1.5], [8., 0.], [12., 0.], [12., 4.],
        [8., 4.], [8., 2.5], [4., 2.5], [4., 4.], [0., 4.]]);
    let mut islands = rect.clone();
    islands.extend(polygon(&[[12., 0.], [13., 0.], [13., 1.], [12., 1.]]));
    for (key, curves, distance, side, shell) in [
        ("before-collapse", &rect, 2.75, 1, false),
        ("point-line-collapse", &rect, 3., 1, false),
        ("after-collapse", &rect, 3.25, 1, false),
        ("after-collapse-shell", &rect, 3.25, 1, true),
        ("other-side-survives", &rect, 3.25, 3, true),
        ("island-disappears", &islands, 1., 1, false),
        ("neck-splits", &neck, 0.75, 1, false),
    ] {
        let references: Vec<_> = curves.iter().map(Some).collect();
        let result = create_offset_profile(&mut k, &references, distance, side, false, shell);
        if let Ok(body) = result {
            let count = faces(&body, None)?.len();
            let body = Body::from_kernel(body);
            let area = if count == 0 { 0. } else { body.area(1e-8)? };
            let (record, _) = body.to_record()?;
            let loops = record.faces.iter().map(|f| f.loops.len()).sum::<usize>();
            print_row(key, vec![1., count as f64, loops as f64, area]);
        } else {
            print_row(key, vec![0.]);
        }
    }
    Ok(())
}

fn seam(k: &Kernel, body: &Brep, x: f64, y: f64) -> Result<EdgeId, Box<dyn Error>> {
    for id in edges(body, None)? {
        let edge = body.edge(id)?;
        let p = edge.curve.as_ref().ok_or("missing curve")?.evaluate_point(k, edge.interval.evaluate(0.5))?;
        if (p - Vec3::new(x, y, 1.)).length() < 1e-8 { return Ok(id); }
    }
    Err("missing seam".into())
}

fn inward_uses(k: &Kernel, body: &mut Brep, id: EdgeId) -> Result<Vec<(i32, EdgeuseId)>, Box<dyn Error>> {
    let t = body.edge(id)?.interval.evaluate(0.5);
    let mut seen = BTreeSet::new();
    let mut result = Vec::new();
    for occurrence in edgeuses(body, id, None, None)? {
        let y = evaluate_binormal(k, body, occurrence, t, true, &BinormalOptions::default())?.binormal.y;
        if y.abs() < 0.9 { continue; }
        let sign = if y < 0. { -1 } else { 1 };
        if seen.insert(sign) { result.push((sign, occurrence)); }
    }
    result.sort_by_key(|p| p.0);
    if result.len() == 2 { Ok(result) } else { Err("missing opposite seam uses".into()) }
}

fn polygon(points: &[[f64; 2]]) -> Vec<Curve> {
    let point = |[x, y]: [f64; 2]| Vec3::new(x, y, 0.);
    (0..points.len()).map(|i| Curve::from(Line::from_points(
        point(points[i]), point(points[(i + 1) % points.len()]), 3))).collect()
}

fn print_row(key: &str, row: Vec<f64>) {
    print!("{key}");
    for x in row { print!("\t{x:.17e}"); }
    println!();
}
