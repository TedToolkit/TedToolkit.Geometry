// Replays the defined cylinder rim chamfers from SolidCore's issue_420_chamfer_on_arc.
use solidcore::{Kernel, SolidError,
    blend::{definition_check::BlendFaceKind, fillet_executive::{NoRoomReason, session::FilletSession}},
    surface::{procedural_blend::chamfer::ChamferSize, surface::SurfaceKind},
    topology::{brep::p5::{StitchAndOrientOptions, stitch_and_orient}, edgeuse::p1 as edgeuse, face::p2 as face}};
use solidcore_convert::brep::to_record;
use std::error::Error;

use super::{conical_apex_and_torus_offset::emit, native_exact_canal::{emit_source, observe_inserted}, ring_insertion::{find_rim, make_solid}};

pub fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe().map_err(|error| error.to_string()))?
        .join().map_err(|_| "circular chamfer probe panicked")??;
    Ok(())
}

fn observe() -> Result<(), Box<dyn Error>> {
    for (name, shape, size, along_plane) in [
        ("equal", "cylinder", ChamferSize::Distances([0.75, 0.75]), true),
        ("unequal", "cylinder", ChamferSize::Distances([0.65, 1.25]), true),
        ("angle", "cylinder", ChamferSize::DistanceAngle { distance: 0.75, angle: 1. }, false),
        ("chord", "cylinder", ChamferSize::Chord(1.1), true),
        ("inner", "hollow-inner", ChamferSize::Distances([0.75, 0.6]), true),
        ("boss", "concave-boss", ChamferSize::Distances([0.9, 0.65]), true),
        ("frustum", "frustum", ChamferSize::Chord(0.9), true),
        ("fold", "cylinder", ChamferSize::Distances([3.5, 0.8]), true),
    ] {
        let mut k = Kernel::default();
        let mut body = make_solid(&mut k, shape)?;
        let rim = find_rim(&body, 3., 4.)?;
        if matches!(name, "equal" | "inner" | "boss" | "frustum") {
            emit_source(&mut k, shape, &mut body, &[rim])?;
        }
        let (_, order) = to_record(&mut k, &mut body)?;
        k.blend_face_log = Some(Default::default());
        let (named, result) = {
            let mut session = FilletSession::new(&mut k, &mut body)?;
            let primary = session.blendable_edgeuse(&k, rim)?;
            let f = edgeuse::face(session.target(), primary)?.ok_or("no primary support")?;
            let is_plane = face::surface(session.target(), f)?.is_some_and(|s| matches!(s.kind(), SurfaceKind::Plane(_)));
            let named = if is_plane == along_plane { f } else {
                let second = edgeuse::radial(session.target(), primary)?.ok_or("missing other side")?;
                edgeuse::face(session.target(), second)?.ok_or("no secondary support")?
            };
            session.prepare_chamfers_along(&k, &[rim], &[size], &[named])?;
            (named, session.do_fillet(&mut k))
        };
        let first = order.faces.iter().position(|id| *id == named).ok_or("unmapped first support")? as f64;
        if name == "fold" {
            match result {
                Err(SolidError::FilletRefused { reason: Some(NoRoomReason::OffsetFolds), fit, .. }) if fit.size > 0. => {
                    emit(name, [first, 0., fit.size]);
                    continue;
                }
                other => return Err(format!("expected folded offset, got {other:?}").into()),
            }
        }
        result.map_err(|error| format!("{name}: {error:?}"))?;
        let log = k.blend_face_log.take().ok_or("missing circular chamfer log")?;
        let chamfer = log.last().iter().find(|made| made.kind == BlendFaceKind::Chamfer).ok_or("missing circular chamfer")?;
        let surface = face::surface(&body, chamfer.face)?.ok_or("missing chamfer surface")?;
        let domain = face::uv_domain(&body, chamfer.face)?;
        let mut points = vec![first, 1.];
        for u in [0.13, 0.43, 0.75] {
            for v in [0., 0.3, 0.7, 1.] {
                let p = surface.evaluate_point(&k, domain.evaluate(u, v))?;
                points.extend([p.x, p.y, p.z]);
            }
        }
        emit(name, points);
        stitch_and_orient(&mut k, &mut body, &StitchAndOrientOptions::default())?;
        observe_inserted(name, body)?;
    }
    Ok(())
}
