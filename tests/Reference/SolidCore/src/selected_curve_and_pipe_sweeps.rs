// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::curve::curve::Curve;
use solidcore::geom::attribute::{AttributeStore, ObjectKey};
use solidcore::geom::extent1d::Extent1d;
use solidcore::mass::integrator::properties::{PropertyAttributes, brep_volume};
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::primitive::api_curves::{create_circle, create_ellipse, create_line_segment};
use solidcore::primitive::api_primitives::create_box;
use solidcore::primitive::primitive_creation::SweepOptions;
use solidcore::sweep::api_brep::{
    CurveSweep, create_curve_sweep_from_edges, create_curve_sweep_from_faces, create_pipe_sweep,
};
use solidcore::topology::{EdgeId, FaceId, brep, face, topology_traverser, vertex};
use solidcore::{Brep, Kernel, Point3};
use std::error::Error;

fn top(body: &Brep) -> Result<FaceId, Box<dyn Error>> {
    for id in brep::p1::faces(body, None)? {
        let points = face::p4::vertices(body, id, None, false, None)?;
        if !points.is_empty()
            && points.iter().all(|&v| vertex::point(body, v).is_ok_and(|p| p.z == 4.))
        {
            return Ok(id);
        }
    }
    Err("no top face".into())
}

fn capture(k: &Kernel, key: &str, mut sweep: CurveSweep) -> Result<(), Box<dyn Error>> {
    let body = &mut sweep.brep;
    let solid = brep::p2::is_manifold_solid(body)?;
    let store = AttributeStore::default();
    let attrs = PropertyAttributes { store: &store, key_of: &|_| ObjectKey(0) };
    let volume = brep_volume(k, body, 1e-7, &attrs)?;
    let vertices = brep::p1::vertices(body, None)?;
    print!(
        "{key}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{volume:.17e}",
        sweep.start_faces.len(), sweep.side_faces.len(), sweep.end_faces.len(),
        brep::p1::faces(body, None)?.len(), brep::p1::edges(body, None)?.len(), vertices.len(),
        u8::from(solid),
    );
    for id in vertices {
        let p = vertex::point(body, id)?;
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
    }
    println!();
    Ok(())
}

fn pipe(k: &mut Kernel, key: &str, path: &Curve, radius: f64) -> Result<(), Box<dyn Error>> {
    match create_pipe_sweep(k, radius, Some(path), true) {
        Ok(body) => println!("{key}\t1\t{}\t{}", u8::from(brep::p2::is_manifold_solid(&body)?),
            brep::p1::faces(&body, None)?.len()),
        Err(solidcore::error::SolidError::InvalidInput { .. }) => println!("{key}\t0\t0\t0"),
        Err(e) => return Err(e.into()),
    }
    Ok(())
}

fn wire(k: &mut Kernel, a: Point3, b: Point3, min: f64, max: f64) -> Result<(Brep, EdgeId), Box<dyn Error>> {
    let curve = Curve::from(BSplineCurve::create_line_segment(3, a, b)?);
    let domain = curve.natural_interval();
    let interval = Extent1d::from_min_max(domain.evaluate(min), domain.evaluate(max));
    let mut body = Brep::new_with_infinite_region()?;
    let edge = brep::p5::create_wire_edge_from_curve(k, &mut body, curve, interval)?;
    Ok((body, edge))
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let left = create_box(&mut k, Point3::ZERO, 2., 3., 4.)?;
    let right = create_box(&mut k, Point3::new(6., 0., 0.), 2., 3., 4.)?;
    let a = top(&left)?;
    let b = top(&right)?;
    let path = Curve::from(create_line_segment(Point3::new(0., 0., 4.), Point3::new(0., 0., 9.))?);
    let cap_box = SweepOptions { cap_ends: true, ..SweepOptions::default() };
    let caps = SweepOptions { profile_at_path_start: true, ..cap_box };
    for (key, faces, options) in [
        ("box-default", &[(&left, a)][..], None),
        ("box-capped", &[(&left, a)][..], Some(&cap_box)),
        ("two-faces", &[(&left, a), (&right, b)][..], Some(&caps)),
    ] {
        let result = create_curve_sweep_from_faces(&mut k, faces, Some(&path), None, None, options)?;
        capture(&k, key, result)?;
    }
    let a_edges = topology_traverser::face_edges(&left, a)?;
    let b_edges = topology_traverser::face_edges(&right, b)?;
    let selected: Vec<_> = a_edges.into_iter().zip(b_edges)
        .flat_map(|(a, b)| [(&left, a), (&right, b)]).collect();
    let result = create_curve_sweep_from_edges(&mut k, &selected, Some(&path), None, None, Some(&caps))?;
    capture(&k, "two-edge-owners", result)?;
    let (first, edge1) = wire(&mut k, Point3::new(-5., 0., 4.), Point3::new(5., 0., 4.), 0.5, 0.7)?;
    let (second, edge2) = wire(&mut k, Point3::new(2., -3., 4.), Point3::new(2., 7., 4.), 0.3, 0.6)?;
    let open = SweepOptions { cap_ends: false, ..caps };
    let result = create_curve_sweep_from_edges(
        &mut k, &[(&first, edge1), (&second, edge2)], Some(&path), None, None, Some(&open),
    )?;
    capture(&k, "trimmed-wires", result)?;
    println!("empty\t{}\t{}",
        u8::from(create_curve_sweep_from_faces(&mut k, &[], Some(&path), None, None, None).is_err()),
        u8::from(create_curve_sweep_from_edges(&mut k, &[], Some(&path), None, None, None).is_err()));

    let ellipse = Curve::from(create_ellipse(&k, Point3::ZERO, 2., 4.)?);
    let circle = Curve::from(create_circle(Point3::ZERO, 2.)?);
    for (i, radius) in [0.99, 1.01, 1.5, 3., 5.].into_iter().enumerate() {
        pipe(&mut k, &format!("pipe-ellipse-{i}"), &ellipse, radius)?;
    }
    for (i, radius) in [1.98, 2.02].into_iter().enumerate() {
        pipe(&mut k, &format!("pipe-circle-{i}"), &circle, radius)?;
    }
    let knot = Curve::from(BSplineCurve::create_canonical(&CanonicalData {
        dim: 3,
        degree: 2,
        control_points: &[
            Point3::new(-2., 1., 0.), Point3::new(-1., 0., 0.), Point3::ZERO,
            Point3::new(1., 0., 0.), Point3::new(2., 0., 0.),
        ],
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &[3, 2, 3],
        knots: &[0., 0.5, 1.],
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })?);
    pipe(&mut k, "pipe-knot-left", &knot, 2.002)?;
    Ok(())
}
