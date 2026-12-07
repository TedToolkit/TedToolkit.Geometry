// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the edge-to-edge section blend and planar path sweep.

use std::error::Error;
use solidcore::{
    Brep, Kernel, Vec3,
    curve::{curve::Curve, line::Line},
    primitive::api_curves::create_circle,
    sweep::api_brep::create_sweep_along_planar_path,
    topology::brep::{p1::{edges, faces, regions, vertices}, p2::is_manifold_solid},
};
use solidcore_ops::{
    Body,
    blend_surface::{BlendEdges, BlendSide, blend_edges},
    continuity::ContinuityTolerances,
    order::Order,
    sweep::{Curve as ProfileCurve, planar_faces, railed::Continuity},
};

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let (a, order_a, a_edge) = support(-2., 0., 0., 0.)?;
    let (b, order_b, b_edge) = support(3., 5., 1., 0.)?;
    let (oblique, order_oblique, oblique_edge) = support(3., 5., 1., 0.5)?;
    for (key, first, last, crown, body, order, edge) in [
        ("blend-g0", Continuity::G0, Continuity::G0, [0., 0.], &b, &order_b, b_edge),
        ("blend-g3", Continuity::G3, Continuity::G3, [0., 0.], &b, &order_b, b_edge),
        ("blend-mixed", Continuity::G1, Continuity::G2, [0.4, -0.3], &oblique, &order_oblique, oblique_edge),
    ] {
        let from = BlendSide { body: &a, order: &order_a, edge: a_edge, continuity: first };
        let to = BlendSide { body, order, edge, continuity: last };
        let how = BlendEdges {
            stations: 5, crown, stitch_tolerance: 1e-5,
            seam: ContinuityTolerances {
                gap_mm: 1e-7, angle_rad: 1e-6, curvature_per_mm: 1e-5,
                curvature_change_per_mm2: 1e-5, curvature_change_rate_per_mm3: 1e-5,
            },
        };
        let (blend, seams) = blend_edges(from, to, &how).map_err(|e| format!("{key}: {e}"))?;
        let mut row = vec![blend.area(1e-8)?];
        let g = blend.kernel();
        let face = g.face(g.face_list()[0])?;
        let surface = face.surface.as_ref().ok_or("missing blend support")?;
        for u in [0., 0.22, 0.67, 1.] {
            for v in [0., 0.17, 0.7, 1.] {
                let p = surface.evaluate_point(&k, face.uv_domain.evaluate(u, v))?;
                row.extend([p.x, p.y, p.z]);
            }
        }
        for seam in seams {
            row.extend([seam.order_at_stations.map_or(-1., |x| x as f64), seam.stations.len() as f64]);
            let station = seam.stations[seam.stations.len() / 2];
            row.extend(station.point);
            row.extend([station.gap_mm, station.normal_angle_rad, station.curvature_jump_per_mm,
                station.curvature_change_jump_per_mm2, station.curvature_change_rate_jump_per_mm3]);
        }
        print_row(key, row);
    }

    let mut k = Kernel::default();
    let circle = Curve::from(create_circle(Vec3::ZERO, 1.)?);
    let vertical = segment([0., 0., 0.], [0., 0., 10.]);
    let turn = segment([0., 0., 10.], [5., 0., 15.]);
    for (key, caps) in [("path-open", 0), ("path-start", 1), ("path-end", 2), ("path-capped", 3)] {
        path(key, create_sweep_along_planar_path(&mut k, &[&circle], &[&vertical], true, caps)?)?;
    }
    path("path-miter", create_sweep_along_planar_path(&mut k, &[&circle], &[&vertical, &turn], true, 3)?)?;
    let first = segment([0., 0., 0.], [1., 0., 0.]);
    let last = segment([1., 0., 0.], [1., 1., 0.]);
    path("path-open-profile", create_sweep_along_planar_path(&mut k, &[&first, &last], &[&vertical], false, 3)?)?;
    Ok(())
}

fn support(left: f64, right: f64, z: f64, slope: f64) -> Result<(Body, Order, usize), Box<dyn Error>> {
    let rail = if left < 0. { right } else { left };
    let point = |x: f64, y| [x, y, z + (x - rail) * slope];
    let points = [point(left, 0.), point(right, 0.), point(right, 3.), point(left, 3.)];
    let curves: Vec<_> = (0..points.len()).map(|i| ProfileCurve::Line { start: points[i], end: points[(i + 1) % points.len()] }).collect();
    let body = planar_faces(&curves)?;
    let (record, order) = body.to_record()?;
    for edge in 0..record.edges.len() {
        let [x, y, _] = body.edge_middle(&order, edge)?;
        if (x - rail).abs() < 1e-9 && (y - 1.5).abs() < 1e-9 { return Ok((body, order, edge)); }
    }
    Err("missing blend rail".into())
}

fn segment(a: [f64; 3], b: [f64; 3]) -> Curve {
    Curve::from(Line::from_points(Vec3::from_array(a), Vec3::from_array(b), 3))
}

fn path(key: &str, brep: Brep) -> Result<(), Box<dyn Error>> {
    let solid = is_manifold_solid(&brep)?;
    let mut row = vec![faces(&brep, None)?.len() as f64, edges(&brep, None)?.len() as f64,
        vertices(&brep, None)?.len() as f64, regions(&brep, None)?.len() as f64, f64::from(solid)];
    let body = Body::from_kernel(brep);
    row.push(body.area(1e-8)?);
    row.push(if solid { body.volume(1e-8)? } else { 0. });
    print_row(key, row);
    Ok(())
}

fn print_row(key: &str, row: Vec<f64>) {
    print!("{key}");
    for x in row { print!("\t{x:.17e}"); }
    println!();
}
