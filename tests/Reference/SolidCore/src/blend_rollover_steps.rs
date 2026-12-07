#[allow(dead_code)]
#[path = "blend_rollover_classification.rs"]
mod classification;

mod objects { include!(concat!(env!("OUT_DIR"), "/rail_class_objects.rs")); }

use solidcore::blend::fillet_classification::{FilletBody, FilletClassObject};
use solidcore::blend::fillet_geom::p1::{FilStatus, FilletBrep};
use solidcore::blend::fillet_solver::p2::{find_rollover_side_edge, RolloverSideEdge};
use solidcore::curve::curve::Curve;
use solidcore::error::EntityRef;
use solidcore::intersect::curve_class::{p2::ResetOptions, CurveClassification};
use solidcore::nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface};
use solidcore::primitive::api_primitives::create_box;
use solidcore::query::face::p2::curve_on_classify;
use solidcore::surface::surface::Surface;
use solidcore::topology::{
    brep::{p3::with_kernel_callbacks, p10::merge_curves_on_surface}, edge, edgeuse::p1 as eu,
    face::p4 as face, loopuse::notify_ref, FaceId,
};
use solidcore::{Brep, Kernel, Point3, Vec3};
use std::error::Error;

const TOL: f64 = 1e-6;
const DIP: &[(f64, f64)] = &[(0.5, 0.6), (1.5, -0.3), (2.5, 0.6)];
const CORNER: &[(f64, f64)] = &[(1.25, 0.5), (2.25, -0.5), (3.5, -0.5), (3.5, 1.5), (2.5, 1.5)];

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "rollover steps worker panicked")??;
    Ok(())
}

fn capture() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    for (key, points, convex, from, start, end, follow) in [
        ("leaving", DIP, true, 0, true, true, false),
        ("same-edge", DIP, true, 1, true, true, false),
        ("skip-crash", DIP, false, 0, true, true, false),
        ("unprocessed-start", &[(0.5, -0.3), (1.5, 0.6)][..], true, 0, false, true, false),
        ("unprocessed-end", &[(0.5, 0.6), (1.5, -0.3)][..], true, 0, true, false, false),
        ("corner", CORNER, true, 1, true, true, false),
        ("corner-follow", CORNER, true, 1, true, true, true),
        ("tangent", &[(0.5, 0.4), (2.5, 1.4)][..], true, 0, true, true, false),
    ] {
        let mut body = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
        let face = if key == "tangent" { split_top(&mut k, &mut body)? } else { top_face(&body)? };
        let mut fb = FilletBrep::new();
        let id = classification::make_rail(&k, &body, face, &mut fb, points)?;
        let (a, b) = edge::start_end_vertices(fb.brep(), id)?;
        for (v, ready) in [(a, start), (b, end)] {
            if ready { fb.fillet_vertex_mut(v.ok_or("missing rail end")?)?.set_status(FilStatus::Processed); }
        }
        let primary = eu::primary_edgeuse(fb.brep(), id)?.ok_or("missing rail use")?;
        let mate = eu::mate(fb.brep(), primary)?.ok_or("missing rail mate")?;
        let rail = edge::curve(fb.brep(), id)?.ok_or("missing rail curve")?;
        let mut cc = CurveClassification::new(&k);
        cc.reset(&k, &ResetOptions {
            curve: Some(FilletClassObject::Curve(FilletBody::Pseudo, id)), interval: Some(rail.natural_interval()),
            uv_curve: Some(FilletClassObject::TrimCurve(FilletBody::Pseudo, mate)), zone_tol_3d: TOL, ..Default::default()
        })?;
        curve_on_classify(&k, &body, face, &objects::Objects::new(&body, fb.brep()), true, &mut cc, true, false, true)?;
        let blend = Surface::from(BSplineSurface::create_bilinear_surface(
            Point3::ZERO, Vec3::Y, Vec3::X, Vec3::Y + Vec3::X,
        )?);
        let uv = Curve::from(BSplineCurve::create_line_segment(2, Point3::ZERO, Vec3::X)?);
        let edge_of = |object: FilletClassObject| match object.target_entity().ok()? {
            EntityRef::Edge(id) => Some(id), _ => None,
        };
        let mut choice = RolloverSideEdge { curr_index: from, ..Default::default() };
        find_rollover_side_edge(&k, &fb, &mut body, &cc, id, &uv, &blend, convex, 1e-3, &edge_of, &mut choice)
            .map_err(|error| format!("{key}: {error:?}"))?;
        if follow {
            if choice.rollover_corner_eu.is_none() { return Err("expected a pending corner".into()); }
            let next = RolloverSideEdge {
                curr_index: choice.curr_index, rollover_corner_eu: choice.rollover_corner_eu,
                rollover_corner_v: choice.rollover_corner_v, ..Default::default()
            };
            choice = next;
            find_rollover_side_edge(&k, &fb, &mut body, &cc, id, &uv, &blend, convex, 1e-3, &edge_of, &mut choice)
                .map_err(|error| format!("{key}: {error:?}"))?;
        }
        let truth = |v| f64::from(u8::from(v));
        let mut values = vec![choice.curr_index as f64, truth(choice.trim_side_faces), truth(choice.is_tangential_side_edge),
            truth(choice.opposite_normals), truth(choice.side_edge.is_some())];
        if let Some(id) = choice.side_edge {
            let c = edge::curve(&body, id)?.ok_or("missing selected edge curve")?;
            let p = c.evaluate_point(&k, edge::interval(&body, id)?.mid())?;
            values.extend([p.x, p.y, p.z]);
        }
        values.push(truth(choice.rollover_corner_eu.is_some()));
        if let Some(use_) = choice.rollover_corner_eu {
            let v = choice.rollover_corner_v.ok_or("missing approximate corner")?;
            let p = body.vertex(v)?.point;
            values.extend([p.x, p.y, p.z]);
            let id = eu::edge(&body, use_)?.ok_or("missing continuing edge")?;
            let p = edge::curve(&body, id)?.ok_or("missing continuing curve")?.evaluate_point(&k, edge::interval(&body, id)?.mid())?;
            values.extend([p.x, p.y, p.z]);
        }
        print!("{key}");
        for x in values { print!("\t{x:.17e}"); }
        println!();
    }
    Ok(())
}

fn split_top(k: &mut Kernel, b: &mut Brep) -> Result<FaceId, Box<dyn Error>> {
    let top = top_face(b)?;
    let edge = Curve::from(BSplineCurve::create_line_segment(3, Point3::new(0., 1., 1.), Point3::new(3., 1., 1.))?);
    b.set_editing_enabled(true);
    let saved = k.context.doing_boolean();
    k.context.set_doing_boolean(true);
    let parts = with_kernel_callbacks(k, b, |k, b, env| merge_curves_on_surface(k, b, env,
        &|id, _| notify_ref(EntityRef::Edge(id)), top, TOL, &[edge], None, false));
    k.context.set_doing_boolean(saved);
    for id in std::iter::once(top).chain(parts?.0) {
        let vertices = face::vertices(b, id, None, false, None)?;
        if vertices.iter().all(|v| b.vertex(*v).is_ok_and(|v| v.point.y <= 1.)) {
            return Ok(id);
        }
    }
    Err("missing front piece of tangent top".into())
}

fn top_face(b: &Brep) -> Result<FaceId, Box<dyn Error>> {
    for (id, _) in b.faces().iter() {
        let vertices = face::vertices(b, id, None, false, None)?;
        if !vertices.is_empty() && vertices.iter().all(|v| b.vertex(*v).is_ok_and(|v| v.point.z == 1.)) {
            return Ok(id);
        }
    }
    Err("missing box top".into())
}
