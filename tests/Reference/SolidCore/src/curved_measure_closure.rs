// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises gap_closure in solidcore/src/mass/integrator/properties.rs.

use crate::short_edge_contraction::{Tols, polyhedron};
use solidcore::Kernel;
use solidcore::geom::attribute::{AttributeStore, ObjectKey};
use solidcore::kernel::UpstreamFixes;
use solidcore::mass::integrator::properties::{
    MassPropertyRequest, PropertyAttributes, brep_mass_properties_estimated, brep_volume,
};
use solidcore::math::Vec3;
use solidcore_ops::{make_cylinder, session};
use solidcore_record::brep::{Brep as Record, Curve2, Loop, Surface};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let (cylinder, _) = make_cylinder([0.; 3], 2., 3.)?.to_record()?;
    let mut rim_gap = cylinder.clone();
    shrink_cap(&mut rim_gap)?;
    for (name, record) in [
        ("cylinder", cylinder),
        ("rim-gap", rim_gap),
        ("affine-corner-gap", warp_top("affine-gap")?),
        ("non-affine", warp_top("closed")?),
        ("non-affine-corner-gap", warp_top("gap")?),
        ("non-affine-outside", warp_top("outside")?),
        ("rational-outside", warp_top("rational")?),
        ("rational-positive-denominator", rational_continuation()?),
    ] {
        println!("{name}-record\t{}", serde_json::to_string(&record)?);
        let mut kernel = Kernel::default();
        let (mut body, _) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true)?;
        let store = AttributeStore::default();
        let attributes = PropertyAttributes { store: &store, key_of: &|_| ObjectKey(0) };
        let volume = brep_volume(&kernel, &mut body, 1e-10, &attributes)?;
        let request = MassPropertyRequest::api(1.25, Vec3::new(0.25, -0.5, 0.75));
        let m = brep_mass_properties_estimated(&kernel, &mut body, 1e-10, &request, &attributes)?;
        print!("{name}");
        for value in [volume, m.volume, m.area, m.mass, m.centroid.x, m.centroid.y, m.centroid.z,
            m.inertia.x, m.inertia.y, m.inertia.z, m.products.x, m.products.y, m.products.z]
        {
            print!("\t{value:.17e}");
        }
        println!();
    }
    Ok(())
}

fn shrink_cap(record: &mut Record) -> Result<(), Box<dyn Error>> {
    for edge in &mut record.edges { edge.tolerance = 0.02; }
    for vertex in &mut record.vertices { vertex.tolerance = 0.02; }
    let face = record.faces.iter_mut().find(|face| {
        matches!(face.surface, Surface::Plane { origin, .. } if (origin[2] - 3.).abs() < 1e-8)
    }).ok_or("Missing upper cylindrical cap")?;
    let Surface::Plane { origin, u_axis, v_axis } = face.surface else {
        return Err("Expected a planar cap".into());
    };
    let coordinate = |axis: [f64; 3]| -(origin[0] * axis[0] + origin[1] * axis[1])
        / (axis[0] * axis[0] + axis[1] * axis[1]);
    let center = [coordinate(u_axis), coordinate(v_axis)];
    for r#loop in &mut face.loops {
        let Loop::Edges { edges } = r#loop else { continue; };
        for edge in edges {
            match &mut edge.pcurve {
                Curve2::Spline { points, .. } => for p in points {
                    for i in 0..2 { p[i] = center[i] + (p[i] - center[i]) * 0.999; }
                },
                Curve2::RationalSpline { homogeneous, .. } => for p in homogeneous {
                    for i in 0..2 { p[i] = center[i] * p[2] + (p[i] - center[i] * p[2]) * 0.999; }
                },
            }
        }
    }
    Ok(())
}

fn warp_top(case: &str) -> Result<Record, Box<dyn Error>> {
    let corners = [[0., 0., 0.], [2., 0., 0.], [2., 3., 0.], [0., 3., 0.],
        [0., 0., 4.], [2., 0., 4.], [2., 3., 4.], [0., 3., 4.]];
    let cycles: [&[usize]; 6] = [&[0, 3, 2, 1], &[4, 5, 6, 7], &[0, 1, 5, 4],
        &[1, 2, 6, 5], &[2, 3, 7, 6], &[3, 0, 4, 7]];
    let mut result = polyhedron(&corners, &cycles, Tols { body: 1e-5, edge: 0.02, vertex: 0.02 });
    let top = &mut result.faces[1];
    let u_knots = vec![0., 0., 2., 2.];
    let v_knots = vec![0., 0., 3., 3.];
    let points = vec![vec![corners[4], corners[7]], vec![corners[5], [2.003, 2.998, 4.002]]];
    if case == "rational" {
        let weights = [[1., 1.2], [0.9, 1.1]];
        let homogeneous = points.iter().zip(weights).map(|(row, weights)| {
            row.iter().zip(weights).map(|(&[x, y, z], w)| [x * w, y * w, z * w, w]).collect()
        }).collect();
        top.surface = Surface::RationalSpline { u_knots, v_knots, homogeneous };
    } else if case != "affine-gap" {
        top.surface = Surface::Spline { u_knots, v_knots, points };
    }
    if matches!(case, "gap" | "affine-gap") {
        let Loop::Edges { edges } = &mut top.loops[0] else { return Err("Missing top trims".into()); };
        let Curve2::Spline { points, .. } = &mut edges[2].pcurve else { return Err("Expected a UV line".into()); };
        let end = points.iter_mut().find(|point| point[0] == 0.).ok_or("Missing upper corner")?;
        end[0] += 0.003;
    }
    if matches!(case, "outside" | "rational") {
        let Loop::Edges { edges } = &mut top.loops[0] else { return Err("Missing top trims".into()); };
        for edge in edges {
            let Curve2::Spline { points, .. } = &mut edge.pcurve else { return Err("Expected a UV line".into()); };
            for point in points {
                if *point == [2., 3.] { point[0] = 2.004; }
            }
        }
    }
    Ok(result)
}

// W = (u/2 - 1.01)^2 + .000025. The continuation through u=2.04
// has a positive denominator, but the unrefined exterior Bernstein net has negative weights.
fn rational_continuation() -> Result<Record, Box<dyn Error>> {
    let mut record = warp_top("outside")?;
    let top = &mut record.faces[1];
    let center = 1.01_f64;
    let floor = 0.000025;
    let quadratic = [center * center + floor, center * (center - 1.) + floor,
        (center - 1.) * (center - 1.) + floor];
    let mut homogeneous = Vec::new();
    for i in 0..=3 {
        let fraction = i as f64 / 3.;
        let low = if i < 3 { quadratic[i] * (1. - fraction) } else { 0. };
        let high = if i > 0 { quadratic[i - 1] * fraction } else { 0. };
        let weight = low + high;
        // Multiply the original bilinear top by W in homogeneous coordinates.
        homogeneous.push(vec![[2. * high, 0., 4. * weight, weight],
            [2.003 * high, 3. * low + 2.998 * high, 4. * low + 4.002 * high, weight]]);
    }
    top.surface = Surface::RationalSpline {
        u_knots: vec![0., 0., 0., 0., 2., 2., 2., 2.],
        v_knots: vec![0., 0., 3., 3.],
        homogeneous,
    };
    let Loop::Edges { edges } = &mut top.loops[0] else { return Err("Missing upper loop".into()); };
    for edge in edges {
        let Curve2::Spline { points, .. } = &mut edge.pcurve else { return Err("Expected a UV line".into()); };
        for point in points {
            if *point == [2.004, 3.] { point[0] = 2.04; }
        }
    }
    Ok(record)
}
