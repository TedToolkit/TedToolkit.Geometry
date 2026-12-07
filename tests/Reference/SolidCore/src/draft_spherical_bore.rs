// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the spherical bored slab from offset/offset_executive/reach.rs.

use solidcore::{Kernel, Vec3, boolean::api_brep::boolean_with_options, boolean::merge::MergeOptions,
    curve::curve::Curve, geom::{a_object::BooleanOperation, axis2_placement::Axis2Placement}, kernel::UpstreamFixes,
    nurbs::{b_spline_curve::{BSplineCurve, NurbCircleParam}, b_spline_surface_n_lib::p2::OrientType},
    offset::offset_executive::reach::{EdgeBounds, local_extension_reach},
    primitive::api_primitives::{create_box, create_cone_surface, create_cylinder_surface, create_sphere},
    surface::{cone::Cone, surface::{Surface, SurfaceKind}}, sweep::api_brep::create_rotational_sweep,
    topology::{EdgeId, FaceId, face::p2 as face}};
use solidcore_ops::{Body, offset::draft, session};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    for (key, half, degrees) in [("full-one", false, 1f64), ("full-five", false, 5.), ("half-one", true, 1.), ("half-five", true, 5.)] {
        let body = slab(half)?;
        let (record, order) = body.to_record()?;
        let bore = {
            let b = body.kernel();
            order.faces.iter().position(|&id| b.face(id).is_ok_and(|face|
                face.surface.as_ref().is_some_and(|surface| matches!(surface.kind(), SurfaceKind::Cone(cone)
                    if (cone.canonical().radius - 1.).abs() < 1e-10 && cone.is_cylinder())))).ok_or("bore face")?
        };
        let angle = degrees.to_radians();
        let before = body.volume(1e-7)?;
        if degrees == 1. {
            let shape = if half { "half" } else { "full" };
            println!("{shape}-input\t{}", serde_json::to_string(&record)?);
            observe_reach(shape, &body, order.faces[bore], &order.faces, &order.edges)?;
        }
        draft(&body, &order, &[bore], [0.; 3], [0., 0., 1.], [0., 0., 1.], angle)?;
        let [f, e, v] = body.counts()?;
        if !body.is_manifold_solid()? { return Err("the native draft opened".into()); }
        println!("{key}\t{bore}\t{angle:.17e}\t{before:.17e}\t{:.17e}\t{:.17e}\t{f}\t{e}\t{v}", body.volume(1e-7)?, body.area(1e-7)?);
    }
    Ok(())
}

fn observe_reach(shape: &str, body: &Body, bore: FaceId, faces: &[FaceId], edges: &[EdgeId]) -> Result<(), Box<dyn Error>> {
    use solidcore::error::{Reason, offset::OffsetFailure};
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let body = body.kernel();
    let base = Vec3::new(0., 0., -4.);
    let (sine, cosine) = 0.045_f64.sin_cos();
    let tilted = Axis2Placement::new(Vec3::new(0.16, -0.11, -4.), Vec3::new(cosine, 0., -sine), Vec3::Y);
    let cone = Surface::from(Cone::create_canonical(&k, &tilted, 0.8, 1.2, 8., false, false)?);
    let sphere = create_sphere(&mut k, Vec3::new(0.125, 0.08, 0.04), 3.)?;
    let sphere_id = sphere.faces().ids().next().ok_or("sphere face")?;
    let sphere_support = sphere.face(sphere_id)?.surface.as_ref().ok_or("sphere support")?.clone();
    let lower = faces.iter().copied().find(|&id| body.face(id).is_ok_and(|f|
        f.surface.as_ref().is_some_and(|s| matches!(s.kind(), SurfaceKind::Sphere(_))))).ok_or("lower face")?;
    for (operation, moved, support) in [
        ("reach", bore, Surface::from(create_cone_surface(&k, base, 0.8, 1.2, 8.)?)),
        ("tangent", bore, Surface::from(create_cylinder_surface(&k, base, 3., 8.)?)),
        ("apart", bore, Surface::from(create_cylinder_surface(&k, base, 3.1, 8.)?)),
        ("skew-cone", bore, cone),
        ("eccentric-sphere", lower, sphere_support),
    ] {
        let mut bounds = EdgeBounds::default();
        let mut row = Vec::new();
        for (index, &id) in faces.iter().enumerate() {
            let side = face::outer_faceuse(&body, id)?.ok_or("outward face use")?;
            let reverse = u8::from(body.faceuse(side)?.orientation == OrientType::Opposite);
            let result = local_extension_reach(&k, &body, side, &[(moved, &support)], &[], 1e-3, &mut bounds);
            match result {
                Ok(Some(value)) => {
                    let bits = |ids: &[EdgeId]| -> u64 {
                        ids.iter().map(|id| 1 << edges.iter().position(|edge| edge == id).unwrap()).sum()
                    };
                    row.push(format!("{reverse}\t0\t{:.17e}\t{:.17e}\t{}\t{}", value.reach, value.shift, bits(&value.apart), bits(&value.crossing)));
                }
                Err(error) if matches!(error.failure().map(|failure| &failure.reason),
                    Some(Reason::Offset(OffsetFailure::ReachUncertified { face })) if *face == id) =>
                    row.push(format!("{reverse}\t1\t0\t0\t0\t0")),
                status => return Err(format!("{shape}-{operation} face {index}: {status:?}").into()),
            }
        }
        println!("{shape}-{operation}\t{}", row.join("\t"));
    }
    Ok(())
}

fn slab(half: bool) -> Result<Body, Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let angle = (1.0_f64 / 3.0).acos().to_degrees();
    let arc = Curve::from(BSplineCurve::create_circle_segment(
        3, &Axis2Placement::new(Vec3::ZERO, Vec3::X, Vec3::Z), 3., -angle, angle, NurbCircleParam::Quadratic)?);
    let span = arc.natural_interval();
    let bottom = arc.evaluate_point(&k, span.min())?;
    let top = arc.evaluate_point(&k, span.max())?;
    let side = Curve::from(BSplineCurve::create_line_segment(3, top, bottom)?);
    let ring = create_rotational_sweep(&mut k, &[Some(&side), Some(&arc)], Vec3::ZERO, Vec3::Z, 360., true)?;
    let stock = create_box(&mut k, Vec3::new(-2., if half { 0. } else { -2. }, -4.), 4., if half { 2. } else { 4. }, 8.)?;
    let mut body = boolean_with_options(&mut k, ring, stock, BooleanOperation::Intersection, MergeOptions::default())?.result;
    body.refresh_cached_topology();
    Ok(Body::from_kernel(body))
}
