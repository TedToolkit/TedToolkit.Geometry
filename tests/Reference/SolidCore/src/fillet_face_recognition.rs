// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Brep, Kernel, Vec3};
use solidcore::blend::{fillet_executive::api::fillet_edges,
    identify_fillet::{IdentifyFilletOptions, identify_fillet, identify_fillet_u_or_v}};
use solidcore::nurbs::b_spline_surface::SurfParamType;
use solidcore::primitive::api_primitives::{create_box, create_cylinder};
use solidcore::surface::surface::SurfaceKind;
use solidcore_convert::brep::{Order, to_kernel, to_record};
use solidcore_record::brep as r;
use std::error::Error;

pub(crate) fn main() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let mut rounded = create_box(&mut k, Vec3::ZERO, 20., 20., 20.)?;
    let edge = rounded.edge_list().iter().copied().find(|&id| {
        let edge = rounded.edge(id).unwrap();
        let point = edge.curve.as_ref().unwrap().evaluate_point(&k, edge.interval.evaluate(0.5)).unwrap();
        point.distance(Vec3::new(10., 0., 20.)) < 1e-9
    }).unwrap();
    fillet_edges(&mut k, &mut rounded, &[edge], 2., 1, 1, 1.)?;
    let (data, order) = to_record(&mut k, &mut rounded)?;
    let fillet = order.faces.iter().position(|&id| !matches!(rounded.face(id).unwrap().surface.as_ref().unwrap().kind(),
        SurfaceKind::Plane(_))).unwrap();
    let plane = order.faces.iter().position(|&id| matches!(rounded.face(id).unwrap().surface.as_ref().unwrap().kind(),
        SurfaceKind::Plane(_))).unwrap();
    write_record("rounded-record", &data)?;
    let (mut rounded, order) = to_kernel(&mut k, &data, true)?;
    for (name, face, axis, tangent, manifold, radii) in [
        ("round-default", fillet, None, true, false, false),
        ("round-manifold", fillet, None, true, true, false),
        ("round-permissive", fillet, None, false, false, true),
        ("flat-default", plane, None, true, false, false),
        ("flat-permissive", plane, None, false, true, false),
    ] { observe(&k, &mut rounded, &order, name, face, axis, tangent, manifold, radii)?; }

    let mut cylinder = create_cylinder(&mut k, Vec3::ZERO, 3., 4.)?;
    let (data, order) = to_record(&mut k, &mut cylinder)?;
    let wall = order.faces.iter().position(|&id| !matches!(cylinder.face(id).unwrap().surface.as_ref().unwrap().kind(),
        SurfaceKind::Plane(_))).unwrap();
    write_record("cylinder-record", &data)?;
    let (mut cylinder, order) = to_kernel(&mut k, &data, true)?;
    observe(&k, &mut cylinder, &order, "cylinder-default", wall, None, true, false, false)?;
    observe(&k, &mut cylinder, &order, "cylinder-open-axis", wall, Some(SurfParamType::U), false, false, false)?;
    observe(&k, &mut cylinder, &order, "cylinder-closed-axis", wall, Some(SurfParamType::V), false, false, false)?;

    for (record_name, mixed) in [("split-record", false), ("mixed-record", true)] {
        let data = sheet(mixed);
        write_record(record_name, &data)?;
        let (mut body, order) = to_kernel(&mut k, &data, true)?;
        if mixed {
            observe(&k, &mut body, &order, "unclassified-ribs", 0, Some(SurfParamType::U), false, false, true)?;
        } else {
            for (name, axis, tangent, manifold, radii) in [
                ("split-default", None, true, false, false),
                ("split-variable", Some(SurfParamType::U), false, false, true),
                ("split-transverse", Some(SurfParamType::V), false, false, false),
                ("split-no-lamina", None, true, true, false),
            ] { observe(&k, &mut body, &order, name, 0, axis, tangent, manifold, radii)?; }
        }
    }
    Ok(())
}

fn observe(k: &Kernel, body: &mut Brep, order: &Order, label: &str, face: usize, axis: Option<SurfParamType>,
    tangent: bool, manifold: bool, radii: bool) -> solidcore::Result<()> {
    let options = IdentifyFilletOptions {
        require_tangent: tangent, require_manifold: manifold, want_min_max_radii: radii, ..IdentifyFilletOptions::default()
    };
    let value = if let Some(direction) = axis {
        identify_fillet_u_or_v(k, body, order.faces[face], direction, &options)?
    } else {
        identify_fillet(k, body, order.faces[face], &options)?
    };
    print!("{label}\t{face}\t{}", usize::from(value.is_fillet));
    if value.is_fillet {
        let direction = match axis.unwrap_or(value.rail_direction) {
            SurfParamType::U => 1, SurfParamType::V => 2, _ => 3,
        };
        let range = value.min_max_radii.filter(|r| r.min() <= r.max());
        print!("\t{direction}\t{}\t{}\t{}\t{}\t{}\t{}", value.cross_section, value.solver_type,
            value.radius, value.dist, range.map_or(-1., |r| r.min()), range.map_or(-1., |r| r.max()));
        let ids = order.record_edges();
        for rail in [value.rail_edges_min, value.rail_edges_max] {
            print!("\t{}", rail.len());
            for id in rail { print!("\t{}", ids[&id]); }
        }
    }
    println!();
    Ok(())
}

fn write_record(label: &str, data: &r::Brep) -> Result<(), Box<dyn Error>> {
    println!("{label}\t{}", serde_json::to_string(data)?);
    Ok(())
}

fn sheet(mixed: bool) -> r::Brep {
    use r::{Curve, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace, Region, Shell, Surface, Vertex};
    let u = vec![0., 0., 0.5, 1., 1.];
    let v = vec![0., 0., 0., 1., 1., 1.];
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let rows = if mixed { [(2., 0.), (2., 2.5), (2., 5.)] } else { [(1., 0.), (1.5, 2.5), (2., 5.)] };
    let quarter = |r: f64, z: f64, bend: f64| [[r, 0., z, 1.], [bend*w, bend*w, z*w, w], [0., r, z, 1.]];
    let net = rows.into_iter().enumerate().map(|(i, (r, z))| quarter(r, z, if mixed && i == 1 { 3. } else { r }).to_vec()).collect();
    let a = rows[0].0;
    let b = rows[1].0;
    let c = rows[2].0;
    let points = [[a, 0., 0.], [b, 0., 2.5], [c, 0., 5.], [0., c, 5.], [0., a, 0.]];
    let uv = [[0.,0.], [0.5,0.], [1.,0.], [1.,1.], [0.,1.]];
    let edges = (0..5).map(|i| {
        let j = (i + 1) % 5;
        let curve = match i {
            2 => Curve::RationalSpline { knots: v.clone(), homogeneous: quarter(c, 5., c).to_vec() },
            4 => Curve::RationalSpline { knots: v.clone(), homogeneous: quarter(a, 0., a).into_iter().rev().collect() },
            _ => Curve::Line { start: points[i], end: points[j] },
        };
        Edge { curve, nurbs: None, interval: [0., 1.], vertices: [i as u32, j as u32], tolerance: 1e-5,
            uses: vec![EdgeUseRef { face: 0, r#loop: 0, position: i as u32, upper: false }] }
    }).collect();
    let trims = (0..5).map(|i| OrientedEdge { edge: i as u32, forward: true,
        pcurve: Curve2::Spline { knots: vec![0.,0.,1.,1.], points: vec![uv[i], uv[(i+1)%5]] } }).collect();
    let face = Face { surface: Surface::RationalSpline { u_knots: u, v_knots: v, homogeneous: net },
        nurbs: None, domain: [[0.,1.],[0.,1.]], loops: vec![Loop::Edges { edges: trims }] };
    r::Brep { version: r::VERSION, tolerance: 2e-5, regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }], wires: vec![] }],
        faces: vec![face], edges, vertices: points.into_iter().map(|point| Vertex { point, tolerance: 1e-5 }).collect() }
}
