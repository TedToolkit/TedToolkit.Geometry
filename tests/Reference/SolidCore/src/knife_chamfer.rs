// Replays the equal-distance knife-edge chamfer and the overflow cases from SolidCore.
use solidcore::{Brep, Kernel,
    blend::{definition_check::BlendFaceKind, fillet_executive::{FitKind, NoRoomReason,
        session::{FilletSession, fit_size::knife_chamfer_keeps_nothing}}},
    boolean::api_brep::boolean_difference, curve::curve::Curve, kernel::UpstreamFixes, math::Point3,
    primitive::{api_curves::{create_arc, create_line_segment}, api_primitives::create_sphere},
    sweep::api_brep::create_taper_extrude, surface::procedural_blend::chamfer::ChamferSize,
    topology::{EdgeId, brep::p5::{StitchAndOrientOptions, stitch_and_orient}, edge, face::p2 as face},
};
use solidcore::mass::integrator::properties::brep_volume_default;
use std::error::Error;

use super::{conical_apex_and_torus_offset::emit, native_exact_canal::{emit_source, observe_inserted}};

const RADIUS: f64 = 21.;
const TIP: f64 = 62. + 1. / 6.;

pub fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe().map_err(|error| error.to_string()))?
        .join().map_err(|_| "knife chamfer probe panicked")??;
    Ok(())
}

pub fn run_dimple() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe_dimple().map_err(|error| error.to_string()))?
        .join().map_err(|_| "dimple knife chamfer probe panicked")??;
    Ok(())
}

fn observe_dimple() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let (mut body, edge) = dimple(&mut k)?;
    emit_source(&mut k, "dimple", &mut body, &[edge])?;
    if knife_chamfer_keeps_nothing(&k, &body, edge)?.is_some() {
        return Err("the dimple must prevent the analytic prism limit".into());
    }

    let distance = 200.;
    let suggested = {
        let mut session = FilletSession::new(&mut k, &mut body)?;
        session.prepare_chamfers(&k, &[edge], &[ChamferSize::Distances([distance; 2])])?;
        if session.do_fillet(&mut k).is_ok() || session.error_info().no_room_reason() != Some(NoRoomReason::OverflowKeepsNothing) {
            return Err("missing empty dimple overflow refusal".into());
        }
        let fit = session.fit_size().filter(|fit| fit.kind == FitKind::Radius && fit.edge == Some(edge)).ok_or("missing dimple fit")?;
        session.chamfer_fit(fit).ok_or("missing dimple distance")?
    };
    emit("dimple-refused", [distance, suggested]);

    for (name, d) in [("dimple-small", 2.), ("dimple-retry", suggested), ("dimple-partial", 56.), ("dimple-overflow", 100.)] {
        let (mut body, edge) = dimple(&mut k)?;
        {
            let mut session = FilletSession::new(&mut k, &mut body)?;
            session.prepare_chamfers(&k, &[edge], &[ChamferSize::Distances([d; 2])])?;
            session.do_fillet(&mut k).map_err(|error| format!("{name}: {error:?}"))?;
        }
        stitch_and_orient(&mut k, &mut body, &StitchAndOrientOptions::default())?;
        let sphere_count = body.face_list().iter().filter(|&&face_id| {
            face::surface(&body, face_id).is_ok_and(|surface| surface.is_some_and(|surface| {
                matches!(surface.kind(), solidcore::surface::surface::SurfaceKind::Sphere(_))
            }))
        }).count();
        emit(name, [d, brep_volume_default(&k, &mut body, 1e-10)?, sphere_count as f64]);
        observe_inserted(name, body)?;
    }
    Ok(())
}

fn dimple(k: &mut Kernel) -> Result<(Brep, EdgeId), Box<dyn Error>> {
    let (plate, _) = part(k, false)?;
    let ball = create_sphere(k, Point3::new(10., -10., 0.), 3.)?;
    let body = boolean_difference(k, plate, ball)?;
    let edge = find_tip(k, &body)?;
    Ok((body, edge))
}

fn observe() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let (mut body, rim) = part(&mut k, false)?;
    emit_source(&mut k, "tip", &mut body, &[rim])?;
    let limit = knife_chamfer_keeps_nothing(&k, &body, rim)?.ok_or("missing knife limit")?;
    let (mut split, split_rim) = part(&mut k, true)?;
    emit_source(&mut k, "split-tip", &mut split, &[split_rim])?;
    let split_limit = knife_chamfer_keeps_nothing(&k, &split, split_rim)?.ok_or("missing split wall limit")?;
    emit("limits", [limit, split_limit]);

    for (name, d) in [("small", 0.5), ("ordinary", 2.), ("deep", 5.), ("overflow", 100.), ("retry", limit - 0.01), ("empty", 200.)] {
        let (mut body, rim) = part(&mut k, false)?;
        k.blend_face_log = Some(Default::default());
        {
            let mut session = FilletSession::new(&mut k, &mut body)?;
            session.prepare_chamfers(&k, &[rim], &[ChamferSize::Distances([d, d])])?;
            let result = session.do_fillet(&mut k);
            if name == "empty" {
                if result.is_ok() || session.error_info().no_room_reason() != Some(NoRoomReason::OverflowKeepsNothing) {
                    return Err("missing empty overflow refusal".into());
                }
                let fit = session.fit_size().filter(|fit| fit.kind == FitKind::Radius && fit.edge == Some(rim)).ok_or("missing knife fit")?;
                emit(name, [d, session.chamfer_fit(fit).ok_or("missing knife distance")?]);
                continue;
            }
            result.map_err(|error| format!("{name}: {error:?}"))?;
        }
        let log = k.blend_face_log.take().ok_or("missing knife chamfer log")?;
        let found = log.last().iter().find(|made| made.kind == BlendFaceKind::Chamfer).ok_or("missing knife face")?;
        let surface = face::surface(&body, found.face)?.ok_or("no knife face support")?;
        let bounds = face::uv_domain(&body, found.face)?;
        let mut points = vec![d];
        // These sites measure the original rails on an ordinary chamfer and the extended chord
        // on the retained faces after overflow clipping.
        for v in [0., 1.] {
            let p = surface.evaluate_point(&k, bounds.evaluate(0.5, v))?;
            points.extend([p.x, p.y, p.z]);
        }
        emit(name, points);
        stitch_and_orient(&mut k, &mut body, &StitchAndOrientOptions::default())?;
        emit(&format!("{name}-volume"), [brep_volume_default(&k, &mut body, 1e-11)?]);
        observe_inserted(name, body)?;
    }
    let sizes = [ChamferSize::Distances([2., 3.]), ChamferSize::DistanceAngle { distance: 2., angle: 0.5 }, ChamferSize::Chord(2.)];
    let mut accepted = Vec::new();
    for size in sizes {
        let (mut body, rim) = part(&mut k, false)?;
        let mut session = FilletSession::new(&mut k, &mut body)?;
        accepted.push(f64::from(u8::from(session.prepare_chamfers(&k, &[rim], &[size]).is_ok())));
    }
    emit("other-sizes", accepted);
    Ok(())
}

fn part(k: &mut Kernel, split: bool) -> Result<(Brep, EdgeId), Box<dyn Error>> {
    let p = |x, y| Point3::new(x, y, 0.);
    let line = |a, b| create_line_segment(a, b).map(Curve::from);
    let mut curves = vec![line(p(0., 0.), p(TIP, 0.))?];
    let center = p(TIP, -RADIUS);
    if split {
        curves.push(Curve::from(create_arc(center, RADIUS, 90., 135.)?));
        curves.push(Curve::from(create_arc(center, RADIUS, 135., 180.)?));
    } else {
        curves.push(Curve::from(create_arc(center, RADIUS, 90., 180.)?));
    }
    curves.extend([line(p(TIP - RADIUS, -RADIUS), p(0., -RADIUS))?, line(p(0., -RADIUS), p(0., 0.))?]);
    let refs: Vec<Option<&Curve>> = curves.iter().map(Some).collect();
    let body = create_taper_extrude(k, &refs, 10., 0., 3, false)?;
    let edge = find_tip(k, &body)?;
    Ok((body, edge))
}

fn find_tip(k: &Kernel, body: &Brep) -> Result<EdgeId, Box<dyn Error>> {
    for id in body.edges().ids() {
        let interval = edge::interval(body, id)?;
        let curve = edge::curve(body, id)?.ok_or("no edge geometry")?;
        let at_tip = |p: Point3| (p.x - TIP).abs() < 1e-6 && p.y.abs() < 1e-6;
        let p = curve.evaluate_point(k, interval.min())?;
        let q = curve.evaluate_point(k, interval.max())?;
        if at_tip(p) && at_tip(q) && (p.z - q.z).abs() > 5. {
            return Ok(id);
        }
    }
    Err("missing vertical knife edge".into())
}
