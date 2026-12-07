// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::curve::curve::Curve;
use solidcore::error::primitive::PrimitiveFailure;
use solidcore::error::topology::TopologyFailure;
use solidcore::geom::attribute::{AttributeStore, ObjectKey};
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::mass::integrator::properties::{PropertyAttributes, brep_volume};
use solidcore::nurbs::b_spline_curve::p1::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType, NurbCircleParam};
use solidcore::primitive::api_curves::create_arc;
use solidcore::primitive::primitive_creation::{model::PrimitiveModel, p1::{PrimitiveCreation, extend_path_curves}};
use solidcore::topology::brep::{p1, p2};
use solidcore::{Brep, Kernel, Point3, Vec3};
use std::error::Error;

fn line(start: Point3, end: Point3) -> solidcore::Result<Curve> {
    BSplineCurve::create_line_segment(3, start, end).map(Curve::from)
}

fn polyline(points: &[Point3]) -> solidcore::Result<Vec<Curve>> {
    points.windows(2).map(|pair| line(pair[0], pair[1])).collect()
}

fn profile(radius: f64, center_y: f64) -> solidcore::Result<Curve> {
    BSplineCurve::create_circle_segment(
        3, &Axis2Placement::new(Point3::new(0., center_y, 0.), Vec3::Y, Vec3::Z),
        radius, 0., 360., NurbCircleParam::Quadratic,
    ).map(Curve::from)
}

fn sweep(k: &mut Kernel, profile: Curve, path: &[Curve], tol: f64, cap: bool) -> solidcore::Result<Brep> {
    PrimitiveModel::build_new(k, |_, model| {
        let id = PrimitiveCreation::create_sweep_along_planar_path(
            model, PrimitiveModel::MAIN, &[profile], path, tol, cap, cap, true,
        )?;
        model.take_brep(id)
    }).map(|(_, body)| body)
}

fn capture(key: &str, profile: Curve, paths: &[Curve], tol: f64, cap: bool) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    match sweep(&mut k, profile, paths, tol, cap) {
        Ok(mut body) => {
            let attrs = PropertyAttributes {
                store: &AttributeStore::default(),
                key_of: &|_| ObjectKey(0),
            };
            let volume = brep_volume(&k, &mut body, 1e-7, &attrs)?;
            println!("{key}\t0\t{}\t{}\t{}\t{}\t{volume:.17e}",
                p1::faces(&body, None)?.len(), p1::edges(&body, None)?.len(), p1::vertices(&body, None)?.len(),
                u8::from(p2::is_manifold_solid(&body)?));
        }
        Err(error) => {
            let code = match (error.primitive_failure(), error.topology_failure()) {
                (Some(PrimitiveFailure::Failed("the path turns back on itself at a corner")), _) => 1,
                (Some(PrimitiveFailure::Failed("the sweep does not close")), _) => 2,
                (_, Some(TopologyFailure::Failed("the point is on the curve"))) => 3,
                _ => {
                    eprintln!("{key}: {error:?}");
                    4
                }
            };
            println!("{key}\t{code}");
        }
    }
    Ok(())
}

fn capture_extension(key: &str, corners: &[Point3], curved: bool, closed: bool, periodic: bool)
    -> Result<(), Box<dyn Error>> {
    let mut paths = if curved {
        vec![BSplineCurve::create_canonical(&CanonicalData {
            dim: 3, degree: 2, control_points: &corners[..3],
            knot_multiplicities: &[3, 3], knots: &[0., 1.], weights: None, trim: None,
            form: BSplineCurveForm::Unspecified, knot_type: KnotType::Unspecified,
        })?]
    } else {
        Vec::new()
    };
    for pair in corners[if curved { 2 } else { 0 }..].windows(2) {
        paths.push(BSplineCurve::create_line_segment(3, pair[0], pair[1])?);
    }
    let extended = extend_path_curves(&paths, closed, periodic, 0.5)?;
    print!("{key}\t{}", extended.len());
    for path in extended {
        for t in [path.natural_interval().min(), path.natural_interval().max()] {
            let p = path.evaluate_point(t)?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
        }
    }
    println!();
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let corner = Point3::new(10., 0., 0.);
    for (angle, shift) in [
        (0.5_f64, 0.), (1., 0.), (1.2, 0.), (2.5, 0.), (10., 0.),
        (30., 0.), (41., 0.), (42., 0.), (12., 3.),
    ] {
        let a = angle.to_radians();
        let end = Point3::new(10. - 10. * a.cos(), 10. * a.sin(), 0.);
        let key = if shift == 0. { format!("turn-{angle}") } else { "turn-shifted".to_string() };
        capture(&key, profile(1., shift)?, &polyline(&[Point3::ZERO, corner, end])?, 1e-3, true)?;
    }
    for (key, height) in [("closed-thin", 0.1), ("closed-valid", 10.)] {
        let path = polyline(&[Point3::ZERO, corner, Point3::new(10., height, 0.), Point3::ZERO])?;
        capture(key, profile(0.01, 0.)?, &path, 1e-3, false)?;
    }
    let elbow = polyline(&[Point3::ZERO, Vec3::X, Point3::new(1., 1., 0.)])?;
    for (key, radius) in [("small-refused", 0.6e-3), ("small-valid", 5e-3)] {
        let circle = Curve::from(create_arc(Point3::ZERO, radius, 0., 360.)?);
        capture(key, circle, &elbow, 1e-3, true)?;
    }
    for angle in [0.001_f64, 0.1, 1., 3.] {
        let a = angle.to_radians();
        let end = Point3::new(corner.x + 10. * a.cos(), 10. * a.sin(), 0.);
        capture(&format!("shallow-{angle}"), profile(1., 0.)?,
            &polyline(&[Point3::ZERO, corner, end])?, 1e-3, true)?;
    }
    let arc = Curve::from(create_arc(Point3::new(0., 10., 0.), 10., 270., 360.)?);
    let after = line(Point3::new(10., 10., 0.), Point3::new(20., 10., 0.))?;
    capture("arc-line", profile(0.5, 0.)?, &[arc.clone(), after], 1e-4, true)?;
    let before = line(Point3::new(0., -10., 0.), Point3::ZERO)?;
    capture("line-arc", profile(0.5, 0.)?, &[before, arc], 1e-4, true)?;
    capture_extension("extend-open",
        &[Point3::ZERO, Vec3::X, Point3::new(2., 0., 0.), Point3::new(2., 2., 0.)], false, false, false)?;
    capture_extension("extend-closed",
        &[Point3::ZERO, Vec3::X, Point3::new(1., 1., 0.), Point3::ZERO], false, true, false)?;
    capture_extension("extend-periodic",
        &[Point3::ZERO, Vec3::X, Point3::new(1., 1., 0.), Point3::new(-1., 1., 0.), -Vec3::X, Point3::ZERO],
        false, true, true)?;
    capture_extension("extend-curved",
        &[Point3::ZERO, Point3::new(2., 0., 0.), Point3::new(2., 2., 0.), Point3::new(4., 2., 0.)],
        true, false, false)?;
    Ok(())
}
