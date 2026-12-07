// Captures the original ring and the two mixed corner faces of SolidCore's rounds_together_r2 regression.
use crate::tangent_end_round::{find_edge, peg};
use solidcore::{
    Brep, Kernel,
    blend::{
        blend_corner::mixed::{MixedRing, algebra::{Crv, c1, compose, deriv, eval, srf_deriv_v, srf_from_bspline, sum, times, unit_weights}},
        fillet_executive::session::FilletSession,
        fillet_section::station::as_b_spline,
        fillet_solver::p1::FilletSurfaceGeneratorType,
    },
    geom::attribute::AttributeStore,
    kernel::UpstreamFixes,
    mass::integrator::properties::{brep_area, brep_volume_default, face_area},
    math::{Point2, Point3},
    nurbs::b_spline_surface_n_lib::p2::OrientType,
    query::api_queries::edge_closest_point,
    surface::procedural_blend::{
        BlendRef, convert::{corner_rebuild, corner_to_record},
        record::{BezierCurveRecord, CornerRecord, MixedCornerRecord, MixedSideRecord, NurbsSurfaceRecord, SupportRecord},
    },
    topology::{
        EdgeId, FaceId, VertexId,
        api_files::read_brep_from_file,
        brep::{p5::{StitchAndOrientOptions, stitch_and_orient}, p10::TopologyEnv, validation::{CheckLevel, check_brep}},
        edge, edgeuse::p1 as edgeuse, face, loopuse, vertex,
        topology::NotifyRecords,
    },
};
use solidcore_convert::brep::to_record;
use solidcore_step::write::{GeomWriter, Writer, topology};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| measure()
            .and_then(|()| drafted_ring_probe())
            .and_then(|()| peg_round_probe([0.125, 0.25], "small"))
            .and_then(|()| peg_round_probe([5., 5.], "wide"))
            .and_then(|()| chamfer_probe([2., 2.], "chamfer"))
            .and_then(|()| chamfer_probe([1.25, 2.], "unequal-chamfer"))
            .and_then(|()| {
                let (kernel, body, edges) = drafted_peg()?;
                measure_chamfer(kernel, body, edges, [2., 2.], "drafted-chamfer")
            })
            .map_err(|err| err.to_string()))?
        .join().map_err(|_| "mixed corner probe panicked")??;
    alignment_probe()
}

fn measure() -> Result<(), Box<dyn Error>> {
    let (mut k, mut body) = peg()?;
    for &name in UpstreamFixes::NAMES {
        *k.fixes.flag_mut(name).ok_or("missing SolidCore fix")? = true;
    }
    let p = Point3::new;
    let (front, _) = find_edge(&body, p(0., 0., 10.), p(40., 0., 10.))?;
    let (concave, _) = find_edge(&body, p(40., 0., 10.), p(40., 16., 10.))?;
    let baseline = solid_measure(&k, &mut body)?;
    round_and_read_ring(&mut k, &mut body, [front, concave], [2., 2.], "ring")?;
    stitch_and_orient(&mut k, &mut body, &StitchAndOrientOptions::default())?;
    if !check_brep(&mut k, &mut body, CheckLevel::Level2)?.lines().is_empty() {
        return Err("invalid mixed round body".into());
    }
    emit_delta("mixed", baseline, solid_measure(&k, &mut body)?);

    for &id in body.face_list() {
        let Some(surface) = face::surface(&body, id)? else { continue };
        let Some(BlendRef::Corner { corner: definition, net }) = surface.procedural_blend() else { continue };
        let record = corner_to_record(&k, surface)?;
        let CornerRecord::Mixed(corner) = &record else { continue };
        if corner.bilinear || corner.sides.len() != 4 {
            return Err("expected a four-sided circular mixed corner".into());
        }
        let name = format!("patch-{}", corner.blend);
        topology_probe(&body, id, &name)?;
        trimmed_round_probe(&k, &body, id, &name, corner)?;
        let SupportRecord::Nurbs { form, .. } = &corner.blends[corner.blend as usize] else {
            return Err("expected a NURBS round underlying each mixed corner".into());
        };
        emit_surface(&format!("round-{}-net", corner.blend), form);
        emit_surface(&format!("{name}-form"), &corner.net);
        let common = definition.support(2).ok_or("missing common plane")?.is_planar(&k, corner.tol)?;
        if !common.is_planar {
            return Err("the mixed corner must have a common plane".into());
        }
        println!("{name}-definition\t{}\t{}\t{}\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            corner.blend, corner.trim_side, corner.conic_side, u8::from(corner.transposed),
            common.point.x, common.point.y, common.point.z, common.normal.x, common.normal.y, common.normal.z);
        record_probe(&k, &name, corner)?;
        println!("round-{}-corner-tolerance\t{:.17e}", corner.blend, corner.tol);
        let trim = piecewise(&corner.trim_uv);
        emit_curve(&format!("round-{}-trim", corner.blend), &trim)?;
        let source = definition.support(corner.blend as usize).ok_or("missing mixed corner round surface")?;
        let spline = as_b_spline(&k, source)?.ok_or("missing mixed corner spline form")?;
        let tensor = srf_from_bspline(&spline)?;
        let image = compose(&tensor, &trim)?;
        let field = compose(&srf_deriv_v(&tensor)?, &trim)?;
        print!("round-{}-homogeneous-jets", corner.blend);
        for i in 0..=64 {
            let t = f64::from(i) / 64.;
            for value in eval(&image, t)?.into_iter().chain(eval(&field, t)?) {
                print!("\t{value:.17e}");
            }
        }
        println!();
        let unit = unit_weights(&image)?;
        print!("round-{}-unit-image\t{}", corner.blend, unit.deg().ok_or("missing normalized trim degree")?);
        for i in 0..=64 {
            for value in eval(&unit, f64::from(i) / 64.)? {
                print!("\t{value:.17e}");
            }
        }
        println!();
        for (index, side) in corner.sides.iter().enumerate() {
            let curve = piecewise(&side.c);
            emit_curve(&format!("{name}-side-{index}"), &curve)?;
            emit_curve(&format!("{name}-field-{index}"), &transverse(side, &curve)?)?;
            emit_curve(&format!("{name}-direction-{index}"), &piecewise(&side.dir))?;
            if side.has_t {
                emit_curve(&format!("{name}-tangent-{index}"), &piecewise(&side.t))?;
            } else {
                println!("{name}-tangent-{index}\t0");
            }
            print!("{name}-frame-{index}");
            for value in side.val[0].iter().chain(&side.der[0]).chain(&side.val[1]).chain(&side.der[1]) {
                print!("\t{value:.17e}");
            }
            println!();
            if side.shared {
                print!("{name}-shared-ends");
                for end in 0..2 {
                    for value in side.dir_val[end].iter().chain(&side.dir_der[end]).chain(&side.dir_k[end]) {
                        print!("\t{value:.17e}");
                    }
                }
                println!();
            }
        }
        print!("{name}-samples");
        for iu in 0..=8 {
            for iv in 0..=8 {
                let (u, v) = (f64::from(iu) / 8., f64::from(iv) / 8.);
                let uv = if corner.transposed { Point2::new(v, u) } else { Point2::new(u, v) };
                let (q, du, dv) = net.evaluate_1st_derivatives(&k, uv, false, false)?;
                let (du, dv) = if corner.transposed { (dv, du) } else { (du, dv) };
                for value in [u, v, q.x, q.y, q.z, du.x, du.y, du.z, dv.x, dv.y, dv.z] {
                    print!("\t{value:.17e}");
                }
            }
        }
        println!();
    }
    Ok(())
}

fn round_and_read_ring(k: &mut Kernel, body: &mut Brep, edges: [EdgeId; 2], radii: [f64; 2], prefix: &str) -> Result<(), Box<dyn Error>> {
    let original = body.clone_standing_for_self()?;
    let mut session = FilletSession::new(k, body)?;
    session.prepare_per_edge_constant_radius(k, &edges, &radii, &[FilletSurfaceGeneratorType::Circular; 2], 1, 1.)?;
    session.do_fillet(k)?;
    let mut found = false;
    for id in session.fillet_corners()? {
        let corner = session.corner(id)?;
        if let Some(mixed) = &corner.mixed {
            if found {
                return Err("expected only one mixed ring".into());
            }
            ring_probe(&original, mixed.ring, corner.vertex.ok_or("mixed ring has no vertex")?,
                corner.tangency_tol_radians, prefix)?;
            found = true;
        }
    }
    if !found {
        return Err("mixed ring is missing from the native fillet session".into());
    }
    Ok(())
}

// Uses the body and picks from issue_2368_together_r2_keeps_corner_reason.
fn drafted_peg() -> Result<(Kernel, Brep, [EdgeId; 2]), Box<dyn Error>> {
    let input = include_bytes!("../../../../.reference/solidcore-legacy/crates/solidcore/tests/data/issue_2368_solidcraft_together_r2.smb");
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let mut attributes = AttributeStore::default();
    let mut records = NotifyRecords::new();
    let mut env = TopologyEnv {
        all_attributes: &[], attributes: &mut attributes, key_of: &loopuse::notify_ref, records: &mut records, next_key: 1 << 50,
    };
    let mut body = read_brep_from_file(&mut k, Some(input.to_vec()), false, false, &mut env)?;
    body.refresh_cached_topology();
    let pick = |point: Point3| -> Result<EdgeId, Box<dyn Error>> {
        body.edge_list().iter().filter_map(|&id| edge_closest_point(&k, &body, id, point).ok()
                .map(|solution| (solution.closest.distance, id)))
            .min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, id)| id).ok_or_else(|| "no edge for the drafted peg selection".into())
    };
    let edges = [pick(Point3::new(20., 0.87489, 10.))?, pick(Point3::new(32.87489, 8., 10.))?];
    Ok((k, body, edges))
}

fn drafted_ring_probe() -> Result<(), Box<dyn Error>> {
    let (mut k, mut body, edges) = drafted_peg()?;
    if let Some(path) = std::env::var_os("TEDTOOLKIT_MIXED_DRAFTED_STEP_OUTPUT") {
        let (record, _) = to_record(&mut k, &mut body)?;
        let mut writer = Writer::new();
        topology::brep(&mut GeomWriter::new(&mut writer), &record, "drafted mixed round source")?;
        std::fs::write(path, writer.file("drafted-mixed-source.stp", "AUTOMOTIVE_DESIGN"))?;
    }
    let baseline = solid_measure(&k, &mut body)?;
    round_and_read_ring(&mut k, &mut body, edges, [2., 2.], "drafted-ring")?;
    if !check_brep(&mut k, &mut body, CheckLevel::Level2)?.lines().is_empty() {
        return Err("invalid drafted mixed round body".into());
    }
    emit_delta("drafted-mixed", baseline, solid_measure(&k, &mut body)?);
    preparation_probe(&k, &body, "drafted")
}

fn peg_round_probe(radii: [f64; 2], prefix: &str) -> Result<(), Box<dyn Error>> {
    let (mut k, mut body) = peg()?;
    k.fixes = UpstreamFixes::all();
    let p = Point3::new;
    let (front, _) = find_edge(&body, p(0., 0., 10.), p(40., 0., 10.))?;
    let (concave, _) = find_edge(&body, p(40., 0., 10.), p(40., 16., 10.))?;
    let baseline = solid_measure(&k, &mut body)?;
    round_and_read_ring(&mut k, &mut body, [front, concave], radii, &format!("{prefix}-ring"))?;
    if !check_brep(&mut k, &mut body, CheckLevel::Level2)?.lines().is_empty() {
        return Err(format!("invalid {prefix} mixed round body").into());
    }
    emit_delta(&format!("{prefix}-mixed"), baseline, solid_measure(&k, &mut body)?);
    preparation_probe(&k, &body, prefix)
}

fn chamfer_probe(offsets: [f64; 2], prefix: &str) -> Result<(), Box<dyn Error>> {
    let (mut k, body) = peg()?;
    k.fixes = UpstreamFixes::all();
    let p = Point3::new;
    let (front, _) = find_edge(&body, p(0., 0., 10.), p(40., 0., 10.))?;
    let (concave, _) = find_edge(&body, p(40., 0., 10.), p(40., 16., 10.))?;
    measure_chamfer(k, body, [front, concave], offsets, prefix)
}

fn measure_chamfer(mut k: Kernel, mut body: Brep, edges: [EdgeId; 2], offsets: [f64; 2], prefix: &str)
    -> Result<(), Box<dyn Error>>
{
    let baseline = solid_measure(&k, &mut body)?;
    {
        let mut session = FilletSession::new(&mut k, &mut body)?;
        session.prepare_per_edge_constant_radius(&mut k, &edges, &offsets,
            &[FilletSurfaceGeneratorType::Linear; 2], 1, 1.)?;
        session.do_fillet(&mut k)?;
    }
    if !check_brep(&mut k, &mut body, CheckLevel::Level2)?.lines().is_empty() {
        return Err(format!("invalid {prefix} body").into());
    }
    emit_delta(prefix, baseline, solid_measure(&k, &mut body)?);
    let mut count = 0;
    for &id in body.face_list() {
        let Some(surface) = face::surface(&body, id)? else { continue };
        let Some(BlendRef::Corner { corner: definition, .. }) = surface.procedural_blend() else { continue };
        let CornerRecord::Mixed(corner) = corner_to_record(&k, surface)? else { continue };
        if !corner.bilinear || corner.sides.len() != 4 {
            return Err("expected a four-sided linear mixed corner".into());
        }
        let name = format!("{prefix}-{}", corner.blend);
        topology_probe(&body, id, &name)?;
        trimmed_round_probe(&k, &body, id, &name, &corner)?;
        let common = definition.support(2).ok_or("missing common plane")?.is_planar(&k, corner.tol)?;
        let SupportRecord::Nurbs { form, .. } = &corner.blends[corner.blend as usize] else {
            return Err("expected a NURBS support underlying the mixed chamfer".into());
        };
        println!("{name}-definition\t{}\t{}\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            corner.trim_side, corner.conic_side, u8::from(corner.transposed), corner.tol,
            common.point.x, common.point.y, common.point.z, common.normal.x, common.normal.y, common.normal.z);
        emit_surface(&format!("{name}-form"), &corner.net);
        emit_surface(&format!("{name}-support"), form);
        emit_curve(&format!("{name}-trim"), &piecewise(&corner.trim_uv))?;
        for (index, side) in corner.sides.iter().enumerate() {
            emit_curve(&format!("{name}-side-{index}"), &piecewise(&side.c))?;
        }
        corner_rebuild(&k, &CornerRecord::Mixed(corner))?;
        count += 1;
    }
    if count != 2 {
        return Err("expected both mixed chamfer faces".into());
    }
    Ok(())
}

fn solid_measure(k: &Kernel, body: &mut Brep) -> Result<[f64; 5], Box<dyn Error>> {
    if !solidcore::topology::brep::p2::is_manifold_solid(body)? {
        return Err("expected one closed manifold mixed round body".into());
    }
    Ok([body.face_list().len() as f64, body.edge_list().len() as f64, body.vertex_list().len() as f64,
        brep_area(k, body, 1e-10)?, brep_volume_default(k, body, 1e-9)?])
}

fn emit_delta(name: &str, before: [f64; 5], after: [f64; 5]) {
    print!("{name}-body");
    for (a, b) in before.into_iter().zip(after) {
        print!("\t{:.17e}", b - a);
    }
    println!();
}

fn preparation_probe(k: &Kernel, body: &Brep, prefix: &str) -> Result<(), Box<dyn Error>> {
    for &id in body.face_list() {
        let Some(surface) = face::surface(body, id)? else { continue };
        let Some(BlendRef::Corner { .. }) = surface.procedural_blend() else { continue };
        let CornerRecord::Mixed(corner) = corner_to_record(k, surface)? else { continue };
        let SupportRecord::Nurbs { form, .. } = &corner.blends[corner.blend as usize] else {
            return Err("expected a NURBS round underlying the mixed corner".into());
        };
        emit_surface(&format!("{prefix}-round-{}-net", corner.blend), form);
        println!("{prefix}-round-{}-corner-tolerance\t{:.17e}", corner.blend, corner.tol);
        topology_probe(body, id, &format!("{prefix}-patch-{}", corner.blend))?;
        trimmed_round_probe(k, body, id, &format!("{prefix}-patch-{}", corner.blend), &corner)?;
    }
    Ok(())
}

fn trimmed_round_probe(k: &Kernel, body: &Brep, patch: FaceId, name: &str, corner: &MixedCornerRecord)
    -> Result<(), Box<dyn Error>>
{
    let area = face_area(k, &mut body.clone_standing_for_self()?, patch, 1e-10)?;
    println!("{name}-area\t{area:.17e}");
    let boundary = piecewise(&corner.sides[corner.trim_side as usize].c);
    let point = |row: [f64; 4]| Point3::new(row[0] / row[3], row[1] / row[3], row[2] / row[3]);
    let (contact, _) = find_edge(body, point(eval(&boundary, 0.)?), point(eval(&boundary, 1.)?))?;
    let mut outer = Vec::new();
    for use_id in edge::edgeuses(body, contact, None, None)? {
        if let Some(face) = edgeuse::face(body, use_id)? {
            if face != patch && !outer.contains(&face) {
                outer.push(face);
            }
        }
    }
    let [round] = outer.as_slice() else { return Err("expected one round adjacent to the patch".into()); };
    topology_probe(body, *round, &format!("{name}-round"))?;
    let (a, b) = edge::start_end_vertices(body, contact)?;
    let mut ribs = Vec::new();
    for id in face::edges(body, *round, None, false, None)? {
        let (first, last) = edge::start_end_vertices(body, id)?;
        if first != a && first != b && last != a && last != b {
            ribs.push((id, first, last));
        }
    }
    let [(id, _, _)] = ribs.as_slice() else { return Err("expected one cap opposite the mixed patch".into()); };
    let curve = edge::curve(body, *id)?.ok_or("missing far cap curve")?;
    let interval = edge::interval(body, *id)?;
    print!("{name}-rib");
    for i in 0..=16 {
        let p = curve.evaluate_point(k, interval.evaluate(f64::from(i) / 16.))?;
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
    }
    println!();
    Ok(())
}

fn ring_probe(body: &Brep, ring: MixedRing, vertex_id: VertexId, angle: f64, prefix: &str) -> Result<(), Box<dyn Error>> {
    let origin = vertex::point(body, vertex_id)?;
    println!("{prefix}-settings\t{angle:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", origin.x, origin.y, origin.z);
    for (name, use_id) in [("convex", Some(ring.convex)), ("concave", Some(ring.concave)),
        ("seam", Some(ring.seam)), ("beyond", ring.beyond)] {
        let Some(use_id) = use_id else {
            println!("{prefix}-edge-{name}\t0");
            continue;
        };
        let id = edgeuse::edge(body, use_id)?.ok_or("ring use has no edge")?;
        let (a, b) = edge::start_end_vertices(body, id)?;
        let far = if a == Some(vertex_id) { b } else { a };
        let point = vertex::point(body, far.ok_or("mixed ring edge has no far end")?)?;
        println!("{prefix}-edge-{name}\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
    }
    for (name, face_id) in [("common", ring.t), ("convex-wall", ring.f1), ("concave-wall", ring.f2)] {
        let mut vertices = Vec::new();
        for edge_id in face::edges(body, face_id, None, false, None)? {
            let (a, b) = edge::start_end_vertices(body, edge_id)?;
            for id in [a, b].into_iter().flatten() {
                if !vertices.contains(&id) {
                    vertices.push(id);
                }
            }
        }
        print!("{prefix}-face-{name}");
        for id in vertices {
            let point = vertex::point(body, id)?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
        }
        println!();
    }
    Ok(())
}

fn topology_probe(body: &Brep, id: FaceId, name: &str) -> Result<(), Box<dyn Error>> {
    let loops = face::loops(body, id, false, None)?;
    let [rim] = loops.as_slice() else { return Err("expected one mixed patch loop".into()); };
    let uses = loopuse::loop_edgeuses(body, *rim)?;
    if uses.len() != 4 {
        return Err("expected four mixed patch edges".into());
    }
    let face_use = edgeuse::faceuse(body, uses[0])?.ok_or("missing patch face use")?;
    let reverse = edgeuse::faceuse_orientation(body, face_use)? == OrientType::Opposite;
    print!("{name}-topology");
    for i in 0..uses.len() {
        let use_id = uses[if reverse { uses.len() - 1 - i } else { i }];
        let edge_id = edgeuse::edge(body, use_id)?.ok_or("missing mixed patch edge")?;
        let (mut start, mut end) = edge::start_end_vertices(body, edge_id)?;
        if (edgeuse::orientation(body, use_id)? == OrientType::Opposite) != reverse {
            std::mem::swap(&mut start, &mut end);
        }
        let a = vertex::point(body, start.ok_or("missing mixed patch start")?)?;
        let b = vertex::point(body, end.ok_or("missing mixed patch end")?)?;
        print!("\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            edge_id.index(), a.x, a.y, a.z, b.x, b.y, b.z);
    }
    println!();
    Ok(())
}

fn emit_surface(name: &str, form: &NurbsSurfaceRecord) {
    print!("{name}\t{}\t{}\t{}\t{}", form.u_degree, form.v_degree, form.u_count, form.v_count);
    for value in form.u_knots.iter().chain(&form.v_knots) {
        print!("\t{value:.17e}");
    }
    for (i, point) in form.points.iter().enumerate() {
        let w = form.weights.as_ref().map_or(1., |weights| weights[i]);
        for value in [point[0], point[1], point[2], w] {
            print!("\t{value:.17e}");
        }
    }
    println!();
}

fn record_probe(k: &Kernel, name: &str, corner: &MixedCornerRecord) -> Result<(), Box<dyn Error>> {
    let rebuilt = |data: MixedCornerRecord| corner_rebuild(k, &CornerRecord::Mixed(Box::new(data))).is_ok();
    let ok = rebuilt(corner.clone());
    let mut net = corner.clone();
    let index = (net.net.u_count as usize / 2) * net.net.v_count as usize + net.net.v_count as usize / 2;
    let w = net.net.weights.as_ref().map_or(1., |weights| weights[index]);
    net.net.points[index][2] += 0.5 * w;
    let mut trim = corner.clone();
    let control = &mut trim.trim_uv.seg[0][0];
    control[0] += 0.02 * control[3];
    let mut plane = corner.clone();
    let SupportRecord::Nurbs { form, .. } = &mut plane.common else {
        return Err("expected a common NURBS plane".into());
    };
    for (i, control) in form.points.iter_mut().enumerate() {
        control[2] += 0.5 * form.weights.as_ref().map_or(1., |weights| weights[i]);
    }
    let mut indices = corner.clone();
    indices.trim_side = 4;
    println!("{name}-rebuild\t{}\t{}\t{}\t{}\t{}", u8::from(ok),
        u8::from(rebuilt(net)), u8::from(rebuilt(trim)), u8::from(rebuilt(plane)), u8::from(rebuilt(indices)));
    Ok(())
}

fn alignment_probe() -> Result<(), Box<dyn Error>> {
    let breaks = vec![0., 0.3, 1.];
    let mut guide = Crv {
        brk: breaks.clone(),
        seg: vec![
            vec![[0., 0., 0., 1.], [0.75, 0., 0., 0.75], [2., 0., 0., 1.]],
            vec![[2., 0., 0., 1.], [3.92, 0., 0., 1.4], [4., 0., 0., 0.8]],
        ],
    };
    let mut uv = Crv {
        brk: breaks.clone(),
        seg: vec![
            vec![[0., 0., 0., 1.], [0.4, 0.3, 0., 1.]],
            vec![[0.4, 0.3, 0., 1.], [0.8, 1., 0., 1.]],
        ],
    };
    let mut field = Crv {
        brk: breaks,
        seg: vec![
            vec![[0., 1., 0., 0.], [0., 2., 1., 0.25], [0., 3., 2., 0.5]],
            vec![[0., 3., 2., 0.5], [0., 4., 3., 0.25], [0., 5., 0., -0.5]],
        ],
    };
    emit_curve("alignment-input-guide", &guide)?;
    emit_curve("alignment-input-uv", &uv)?;
    emit_curve("alignment-input-field", &field)?;
    c1(&mut guide, &mut [&mut uv, &mut field])?;
    emit_curve("alignment-output-guide", &guide)?;
    emit_curve("alignment-output-uv", &uv)?;
    emit_curve("alignment-output-field", &field)?;
    emit_curve("alignment-unit-guide", &unit_weights(&guide)?)?;
    Ok(())
}

fn piecewise(curve: &BezierCurveRecord) -> Crv {
    Crv { brk: curve.brk.clone(), seg: curve.seg.clone() }
}

fn emit_curve(name: &str, curve: &Crv) -> Result<(), Box<dyn Error>> {
    print!("{name}\t{}\t{}", curve.deg().ok_or("missing curve degree")?, curve.brk.len());
    for value in curve.brk.iter().chain(curve.seg.iter().flatten().flatten()) {
        print!("\t{value:.17e}");
    }
    println!();
    Ok(())
}

fn transverse(side: &MixedSideRecord, curve: &Crv) -> Result<Crv, Box<dyn Error>> {
    // The scalar Hermite controls are private to algebra.rs; all products and sums use its public routines.
    let hermite = |i: usize| Crv {
        brk: vec![0., 1.],
        seg: vec![[side.val[0][i], side.val[0][i] + side.der[0][i] / 3.,
            side.val[1][i] - side.der[1][i] / 3., side.val[1][i]]
            .map(|x| [x, 0., 0., 0.]).to_vec()],
    };
    let tangent = if side.has_t { piecewise(&side.t) } else { deriv(curve)? };
    let position = times(&hermite(0), curve)?;
    let tangent = times(&hermite(1), &tangent)?;
    let direction = times(&hermite(2), &piecewise(&side.dir))?;
    Ok(sum(&sum(&position, &tangent, 1., 1.)?, &direction, 1., 1.)?)
}
