#[allow(dead_code)]
#[path = "tangent_rollover_retrace.rs"]
mod retrace;

use solidcore::{
    Brep, EdgeId, FaceId, Kernel, Point3, Vec3,
    blend::{
        fillet_custom_solver::{OffsetSurface, SurfaceId},
        fillet_executive::api::fillet_edges,
        fillet_geom::p1::{FilletBrep, FilletSolverId},
        fillet_solver::p1::{FilletSolver, OffsetSurfaceSlot},
        fillet_standard_solver::p1::ConstantRadiusFs,
        fillet_tangent_rollover::{rolled_edge_point, tangent_rollover_supports},
    },
    curve::curve::Curve,
    error::EntityRef,
    geom::{axis2_placement::Axis2Placement, extent2d::Extent2d, object::ObjectRef},
    intersect::{point_class::{PointClassType, PointClassification}, surface_intersector::p1::{SrfIndex, TsectPnt}},
    mass::integrator::properties::{brep_area, brep_volume_default},
    nurbs::b_spline_curve::BSplineCurve,
    primitive::api_curves::create_arc,
    primitive::api_primitives::{create_box, create_partial_cylinder},
    query::{distance_bound::face_distance_lower_bound, face::p2::{PointClassifyOptions, point_classify}},
    surface::{cone::Cone, offset_surface::SS_UNKNOWN, surface::Surface},
    sweep::api_brep::create_linear_sweep,
    topology::{
        brep::{p2::is_manifold_solid, p3::{self, with_kernel_callbacks}, p9, p10::merge_curves_on_surface, sheet::sheet_on},
        edge, edgeuse::p1 as eu, face::{p1 as face_edit, p4 as face}, loopuse::notify_ref,
    },
};
use solidcore_ops::{Body, stitch::sew};
use std::error::Error;

const RADIUS: f64 = 0.35;
const TOL: f64 = 1e-6;

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| run().map_err(|error| error.to_string()))?
        .join().map_err(|_| "whole tangent rollover worker panicked")??;
    Ok(())
}

fn run() -> Result<(), Box<dyn Error>> {
    if std::env::args().nth(1).as_deref() == Some("fin-seam-transition") {
        return fin_round_on_cylinder(true);
    }
    for (key, y0, y1) in [
        ("narrow", 0.18, 0.18), ("opposed", 0.18, 0.18), ("wide", 0.55, 0.55),
        ("same-width", 0.35, 0.35), ("short-edge", 0.18, 0.18), ("diagonal", 0.55, 0.1),
        ("both-planar", 0.18, 0.18),
    ] {
        let mut k = Kernel::default();
        let mut body = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
        let (guide, seam, near, far) = split_top(&mut k, &mut body, y0, y1)?;
        let other_seam = if key == "both-planar" {
            let wall = edge::faces(&body, guide, None)?.into_iter().find(|&id| id != near).ok_or("missing wall")?;
            let cut = Curve::from(BSplineCurve::create_line_segment(3, Point3::new(0., 0., 0.82), Point3::new(3., 0., 0.82))?);
            split_support(&mut k, &mut body, wall, cut)?;
            Some(retrace::edge_at(&k, &body, Point3::new(1.5, 0., 0.82))?)
        } else {
            None
        };
        if key == "opposed" {
            with_kernel_callbacks(&mut k, &mut body, |k, b, env| face_edit::swap_uv_with_notifications(k, b, far, env))?;
        }
        if key == "short-edge" {
            let t = edge::interval(&body, seam)?.evaluate(0.45);
            with_kernel_callbacks(&mut k, &mut body, |k, b, env| {
                let serial = b.notify_serial().expect("callback scope assigns the body serial");
                p9::make_vertex_split_edge(k, b, seam, t, env, &|id, kind| ObjectRef {
                    key: p3::topology_ref(serial, EntityRef::Edge(id)).key, type_code: kind,
                })
            })?.edges.ok_or("missing split tangent edge")?;
        }
        let guide_uses = edge::edgeuses(&body, guide, None, None)?;
        let eu = *guide_uses.iter().find(|&&id| eu::face(&body, id).ok().flatten() == Some(near))
            .ok_or("no near support on the guide")?;
        let mut pseudo = FilletBrep::new();
        let solver = ConstantRadiusFs::from_edgeuse(&k, &mut body, &mut pseudo, FilletSolverId(0),
            TOL, 0.01, 0.001, RADIUS, RADIUS, eu)?;
        let a = solver.solver.surface(0)?.ok_or("first offset missing")?.surface.offset_distance();
        let b = solver.solver.surface(1)?.ok_or("second offset missing")?.surface.offset_distance();
        let wall_use = solver.solver.edgeuses[1].ok_or("missing wall use")?;
        let wall = eu::face(&body, wall_use)?.ok_or("missing wall")?;
        let decision = tangent_rollover_supports(&k, &mut body, guide, [near, wall], [a, b], 0.001)?
            .ok_or("planar section was not decided")?;
        let mut values = vec![f64::from(u8::from(decision[0].is_some())),
            f64::from(u8::from(decision[1].is_some()))];
        if let Some(change) = decision[0] {
            if change.edge != seam || change.face != far || !change.prismatic_beyond {
                return Err(format!("{key}: wrong destination").into());
            }
            values.push(f64::from(u8::from(change.opposite_normals)));
        } else {
            values.push(0.);
        }
        if decision[1].map(|change| change.edge) != other_seam {
            return Err(format!("{key}: unexpected second support division").into());
        }
        if let Some(change) = decision[1] {
            let other_faces = edge::faces(&body, change.edge, None)?;
            if change.face == wall || !other_faces.contains(&change.face) || !change.prismatic_beyond {
                return Err(format!("{key}: wrong second destination").into());
            }
        }
        let p = rolled_edge_point(&k, &mut body, near, far, Point3::new(1.1, 0., 1.), 0.001)?
            .ok_or("expected a tangent edge seed")?;
        values.extend([p.x, p.y, p.z]);
        if matches!(key, "narrow" | "opposed" | "both-planar") {
            let result = fillet_edges(&mut k, &mut body, &[guide], RADIUS, 1, 1, 1.);
            if let Err(error) = result {
                return Err(format!("{key}: native full tangent insertion: {error:?}").into());
            }
            body.refresh_cached_topology();
            values.extend([body.face_list().len() as f64, body.edge_list().len() as f64, body.vertex_list().len() as f64,
                brep_area(&k, &mut body, 1e-8)?, brep_volume_default(&k, &mut body, 1e-8)?,
                f64::from(u8::from(is_manifold_solid(&body)?))]);
        }
        print!("{key}");
        for v in values { print!("\t{v:.17e}"); }
        println!();
    }
    cylindrical_cases()?;
    closed_dual_cylinder_cases()?;
    concave_step_cases()?;
    sampled_cases()?;
    clearance_cases()?;
    batch_cases()?;
    connected_chain_cases()?;
    split_support_chain_cases()?;
    cylinder_chain_seam_cases()?;
    cylinder_seam_with_feature_vertex()?;
    rounded_cylinder_seam_cases()?;
    cylinder_seam_at_pocket()?;
    open_round_on_cylinder_opening()?;
    open_round_across_opening_seam()?;
    fin_round_on_cylinder(false)
}

// Reproduces the three construction stages of solidcore-ops/tests/tangent_rollover.rs::tube_with_fin
// and the rounded fin cases from #19476 and #19505.
fn fin_round_on_cylinder(transition: bool) -> Result<(), Box<dyn Error>> {
    use solidcore::kernel::UpstreamFixes;
    use solidcore::surface::surface::SurfaceKind;
    use solidcore::topology::brep::seam_turn::turn_seam;
    use solidcore_ops::{BooleanOp, CheckLevel, make_box, make_cylinder, session,
        blend::{Blend, Corners, blend}, boolean::boolean};
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let kernel = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let radius = 10.;
    let pick = |body: &Body, y: f64, z: f64| {
        let b = body.kernel();
        let p = Point3::new((radius * radius - y * y).sqrt(), y, z);
        b.edge_list().iter().position(|&e|
            solidcore::query::api_queries::edge_closest_point(&kernel, &b, e, p)
                .is_ok_and(|hit| hit.closest.distance <= 1e-9))
            .ok_or("missing fin guide")
    };
    let report = |key: &str, b: &Body, ruling: [f64; 2]| -> Result<(), Box<dyn Error>> {
        let [faces, edges, vertices] = b.counts()?;
        let area = b.area(1e-9)?;
        let volume = b.volume(1e-9)?;
        let valid = b.check(CheckLevel::All)?.is_valid();
        let mut seam = 0.;
        let model = b.kernel();
        for &id in model.edge_list() {
            if edge::faces(&model, id, None)?.len() != 1 {
                continue;
            }
            let (Some(a), Some(b)) = edge::start_end_vertices(&model, id)? else { continue };
            let (a, b) = (model.vertex(a)?.point, model.vertex(b)?.point);
            if [a, b].iter().all(|p| (p.x - radius * ruling[0]).hypot(p.y - radius * ruling[1]) <= 1e-9) {
                seam += (a.z - b.z).abs();
            }
        }
        print!("{key}");
        for value in [faces as f64, edges as f64, vertices as f64, area, volume, f64::from(u8::from(valid)), seam] {
            print!("\t{value:.17e}");
        }
        println!();
        Ok(())
    };
    let move_seam = |b: &Body, ruling: [f64; 2]| -> Result<(), Box<dyn Error>> {
        let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
        let mut model = b.kernel();
        let wall = model.faces().ids().find(|&id| model.face(id).is_ok_and(|face|
            matches!(face.surface.as_ref().map(Surface::kind), Some(SurfaceKind::Cone(c))
                if c.is_cylinder() && (c.radius(0.) - radius).abs() <= TOL))).ok_or("missing main cylinder")?;
        let mut support = model.face(wall)?.surface.clone().ok_or("missing main cylinder surface")?;
        let SurfaceKind::Cone(c) = support.kind() else { return Err("expected a cylinder".into()); };
        let base = *c.rev().position();
        let x = Vec3::new(ruling[0], ruling[1], 0.);
        let placed = Axis2Placement::new(base.origin(), x, base.z_axis().cross(x));
        support.transform(&k, &Axis2Placement::from_to(&base, &placed), None)?;
        turn_seam(&mut k, &mut model, wall, support)?;
        Ok(())
    };
    let original = [1., 0.];
    let original_cases = [
        ("fin-at-seam", -0.62, 1.), ("fin-across-seam", -0.31, 1.), ("fin-away-from-seam", 2., 1.),
        ("fin-at-seam-half", -0.62, 0.5), ("fin-at-seam-short", -0.62, 0.85), ("fin-across-seam-short", -0.31, 0.85),
    ];
    let transition_cases = [
        ("seam-90", -0.62, 0.90), ("seam-92", -0.62, 0.92), ("seam-925", -0.62, 0.925),
        ("seam-928", -0.62, 0.928), ("seam-93", -0.62, 0.93), ("seam-94", -0.62, 0.94), ("seam-95", -0.62, 0.95),
        ("seam-955", -0.62, 0.955), ("across-93", -0.31, 0.93), ("away-93", 2., 0.93),
    ];
    let cases: &[_] = if transition { &transition_cases } else { &original_cases };
    for &(key, y, r) in cases {
        let tube = make_cylinder([0.; 3], radius, 75.)?;
        let fin = make_box([9., y, 0.], [6., 0.62, 55.])?;
        let b = boolean(tube, fin, BooleanOp::Union)?.ok_or("missing cylinder-fin union")?;
        if r == 1. {
            report(&format!("{key}-union"), &b, original)?;
        }
        let roots = [pick(&b, y + 0.62, 30.)?, pick(&b, y, 30.)?];
        blend(&b, Blend::Round, &roots, &[1., 1.], &[], Corners::Filled)?;
        if r == 1. {
            report(&format!("{key}-roots"), &b, original)?;
            let shifted = b.copy()?;
            let sine = (y + 0.31) / radius;
            let ruling = if y < 0. { [-1., 0.] } else { [(1. - sine * sine).sqrt(), sine] };
            move_seam(&shifted, ruling)?;
            report(&format!("{key}-moved"), &shifted, ruling)?;
            move_seam(&shifted, original)?;
            report(&format!("{key}-restored"), &shifted, original)?;
        }
        let guide = pick(&b, y + 0.2, 55.)?;
        if transition {
            let [turned, filleted, outward, chord, tolerance] = fin_retry_proof(&b, guide, r, key)?;
            let before = b.volume(1e-9)?;
            let result = blend(&b, Blend::Round, &[guide], &[r], &[], Corners::Filled);
            let refused = matches!(&result, Err(solidcore_ops::Error::TooLarge {
                why: Some(solidcore_ops::RoomReason::RailLeavesFace), ..
            }));
            let preserved = b.volume(1e-9)?.to_bits() == before.to_bits();
            println!("{key}-retry\t{turned}\t{filleted}\t{outward}\t{chord:.17e}\t{tolerance:.17e}\t{}\t{}\t{}",
                u8::from(result.is_ok()), u8::from(refused), u8::from(preserved));
            if result.is_ok() {
                report(&format!("{key}-top"), &b, original)?;
            } else if !preserved {
                return Err(format!("{key}: refused blend changed the source volume").into());
            }
            continue;
        }
        blend(&b, Blend::Round, &[guide], &[r], &[], Corners::Filled)?;
        report(&format!("{key}-top"), &b, original)?;
        report_fin_cliff_contacts(&format!("{key}-cliffs"), &b, y, radius, r)?;
        if r < 1. {
            let model = b.kernel();
            let near = |a: Point3, b: Point3| (a - b).length() <= TOL;
            let mut seam_ribs = 0;
            for &id in model.edge_list() {
                let (Some(a), Some(b)) = edge::start_end_vertices(&model, id)? else { continue };
                let (a, b) = (model.vertex(a)?.point, model.vertex(b)?.point);
                let (p, q) = (Point3::new(radius, 0., 55. + r), Point3::new(radius + r, 0., 55.));
                if (near(a, p) && near(b, q)) || (near(a, q) && near(b, p)) { seam_ribs += 1; }
            }
            let old_roots = [y - 1., y + 1.62].map(|yc|
                Point3::new(radius * (121. - yc * yc).sqrt() / 11., radius * yc / 11., 55.));
            let mut old_vertices = 0;
            for &id in model.vertex_list() {
                let p = model.vertex(id)?.point;
                if old_roots.iter().any(|&old| near(p, old)) { old_vertices += 1; }
            }
            println!("{key}-joints\t{seam_ribs}\t{old_vertices}");
        }
    }
    Ok(())
}

fn fin_retry_proof(body: &Body, guide: usize, radius: f64, key: &str) -> Result<[f64; 5], Box<dyn Error>> {
    use solidcore::blend::{
        blend_corner::rollover::{chain_off_seams, concave_chain_ends, seams_back},
        fillet_executive::session::FilletSession, fillet_solver::p1::FilletSurfaceGeneratorType,
    };
    use solidcore::kernel::UpstreamFixes;
    use solidcore::topology::brep::{outward_solid_failure, p5::{stitch_and_orient, StitchAndOrientOptions}};

    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let mut candidate = p3::brep_copy(&mut k, &body.kernel())?;
    let picked = candidate.edge_list()[guide];
    let turn = chain_off_seams(&mut k, &mut candidate, &[picked], &[radius])?;
    let mut values = [f64::from(u8::from(turn.is_some())), 0., 0., 0., 0.];
    let (edges, sizes) = match &turn {
        Some(edit) => (edit.edges.as_slice(), edit.sizes.as_slice()),
        None => (std::slice::from_ref(&picked), std::slice::from_ref(&radius)),
    };
    let ends = concave_chain_ends(&k, &mut candidate, edges)?;
    {
        let mut session = FilletSession::new(&mut k, &mut candidate)?;
        session.prepare_per_edge_constant_radius(&mut k, edges, sizes, &[FilletSurfaceGeneratorType::Circular], 1, 1.)?;
        session.set_roll_over_pass(ends);
        if session.create_corners(&k, None).and_then(|_| session.do_filleting(&mut k, None)).is_err() {
            return Ok(values);
        }
    }
    values[1] = 1.;
    stitch_and_orient(&mut k, &mut candidate, &StitchAndOrientOptions::default())?;
    if let Some(edit) = turn {
        seams_back(&mut k, &mut candidate, &edit.turned)?;
    }
    values[2] = f64::from(u8::from(outward_solid_failure(&mut k, &mut candidate)?.is_none()));
    if values[2] == 0. && matches!(key, "seam-93" | "seam-94") {
        report_rejected_fin_candidate(&mut k, &mut candidate, key)?;
    }
    candidate.refresh_cached_topology();
    let mut smallest = f64::INFINITY;
    for &id in candidate.edge_list() {
        let (Some(a), Some(b)) = edge::start_end_vertices(&candidate, id)? else { continue };
        if a == b { continue; }
        let (a, b) = (candidate.vertex(a)?.point, candidate.vertex(b)?.point);
        if (a.z - 55.).abs().max((b.z - 55.).abs()) > TOL { continue; }
        let chord = (a - b).length();
        if chord < smallest {
            smallest = chord;
            values[3] = chord;
            values[4] = edge::tolerance(&candidate, id)?;
        }
    }
    Ok(values)
}

fn report_rejected_fin_candidate(k: &mut Kernel, body: &mut Brep, key: &str) -> Result<(), Box<dyn Error>> {
    let (record, order) = solidcore_convert::brep::to_record(k, body)?;
    for (index, &id) in order.edges.iter().enumerate() {
        let Some(curve) = edge::curve(body, id)? else { continue };
        let (length, _) = curve.approximate_length(k, &edge::interval(body, id)?, 5, false)?;
        if length < edge::tolerance(body, id)? - 1e-12 {
            println!("{key}-rejected-edge\t{index}\t{length:.17e}\t{:.17e}", record.edges[index].tolerance);
            println!("{key}-candidate\t{}", serde_json::to_string(&record)?);
            return Ok(());
        }
    }
    Err(format!("{key}: the rejected candidate has no short edge").into())
}

fn report_fin_cliff_contacts(key: &str, body: &Body, lower: f64, tube: f64, round: f64) -> Result<(), Box<dyn Error>> {
    let model = body.kernel();
    let major = tube + round;
    let offset = tube + 1.;
    let mut values = Vec::new();
    for (side, sign) in [(lower, -1.), (lower + 0.62, 1.)] {
        let yc = side + sign;
        let xc = (offset * offset - yc * yc).sqrt();
        let on_tube = Point3::new(tube * xc / offset, tube * yc / offset, 55. + round);
        let hypot = xc.hypot(side);
        let past = hypot < major;
        let root_end = if past {
            Point3::new(xc, side, 55. + round - ((hypot - tube) * (tube + 2. * round - hypot)).sqrt())
        } else {
            let along = (major * major + offset * offset - 1.) / (2. * offset);
            let across = (major * major - along * along).sqrt() * -sign;
            Point3::new((xc * along - yc * across) / offset, (yc * along + xc * across) / offset, 55.)
        };
        let end = if past { Point3::new((major * major - side * side).sqrt(), side, 55.) } else { root_end };
        let registered = |p: Point3| -> Result<Point3, Box<dyn Error>> {
            model.vertex_list().iter().find_map(|&id| {
                let q = model.vertex(id).ok()?.point;
                ((p - q).length() <= TOL).then_some(q)
            }).ok_or_else(|| format!("{key}: missing cliff endpoint {p:?}").into())
        };
        for p in [registered(on_tube)?, registered(root_end)?, registered(end)?] {
            values.extend([p.x, p.y, p.z]);
        }
        values.push(f64::from(u8::from(past)));
    }
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
    Ok(())
}

fn cylinder_chain_seam_cases() -> Result<(), Box<dyn Error>> {
    use solidcore::blend::blend_corner::rollover::{chain_off_seams, seams_back};
    use solidcore::primitive::api_primitives::create_cylinder;
    use solidcore::surface::surface::SurfaceKind;
    for (key, first, other, phase) in [
        ("chain-cylinder-run-on", true, None, 0.0_f64),
        ("chain-cylinder-explicit", true, Some(0.5), 0.),
        ("chain-cylinder-unequal", true, Some(0.6), 0.),
        ("chain-cylinder-away", false, None, 0.),
        ("chain-cylinder-shifted-gap", true, None, 0.2),
    ] {
        let mut k = Kernel::default();
        let mut body = create_cylinder(&mut k, Point3::ZERO, 2., 4.)?;
        let top = body.faces().ids().find(|&id| all_vertices_at(&body, id, |p| p.z == 4.))
            .ok_or("missing cylinder cap")?;
        let y = 3_f64.sqrt();
        let (sin, cos) = phase.sin_cos();
        let chord = |y| Point3::new(cos - y * sin, sin + y * cos, 4.);
        let cut = Curve::from(BSplineCurve::create_line_segment(3, chord(-y), chord(y))?);
        split_support(&mut k, &mut body, top, cut)?;
        let on_rim = |theta: f64| Point3::new(2. * theta.cos(), 2. * theta.sin(), 4.);
        let at = |theta| body.edges().ids().find(|&id|
            solidcore::query::api_queries::edge_closest_point(&k, &body, id, on_rim(theta))
                .is_ok_and(|hit| hit.closest.distance < TOL)).ok_or("missing selected arc");
        let mut selected = vec![at(if first { 0.3 } else { 2. })?];
        let mut sizes = vec![0.5];
        if let Some(size) = other {
            selected.push(at(-0.3)?);
            sizes.push(size);
        }
        let turn = chain_off_seams(&mut k, &mut body, &selected, &sizes)?;
        let mut values = vec![0.; 7];
        if let Some(off) = turn {
            let [turned] = off.turned.as_slice() else { return Err("expected one cylinder turn".into()); };
            let SurfaceKind::Cone(cylinder) = turned.turned.kind() else { return Err("expected a cylinder".into()); };
            let x = cylinder.rev().position().x_axis();
            let [guide] = off.edges.as_slice() else { return Err("expected one coalesced arc".into()); };
            let (s, e) = edge::start_end_vertices(&body, *guide)?;
            let a = body.vertex(s.ok_or("missing arc start")?)?.point;
            let b = body.vertex(e.ok_or("missing arc end")?)?.point;
            let (low, high) = if a.y < b.y { (a, b) } else { (b, a) };
            values = vec![1., x.x, x.y, low.x, low.y, high.x, high.y];
            values.extend(measure_seam_body(&mut k, &mut body)?);
            values.push(f64::from(u8::from(has_support_divider(&k, &body, Point3::new(2. * x.x, 2. * x.y, 2.)))));
            values.push(f64::from(u8::from(has_support_divider(&k, &body, Point3::new(cos, sin, 4.)))));
            seams_back(&mut k, &mut body, &off.turned)?;
            values.extend(measure_seam_body(&mut k, &mut body)?);
            values.push(f64::from(u8::from(has_support_divider(&k, &body, Point3::new(2., 0., 2.)))));
        }
        print!("{key}");
        for value in values { print!("\t{value:.17e}"); }
        println!();
    }
    Ok(())
}

fn measure_seam_body(k: &mut Kernel, b: &mut Brep) -> Result<[f64; 6], Box<dyn Error>> {
    b.refresh_cached_topology();
    Ok([b.face_list().len() as f64, b.edge_list().len() as f64, b.vertex_list().len() as f64,
        brep_area(k, b, 1e-8)?, brep_volume_default(k, b, 1e-8)?,
        f64::from(u8::from(is_manifold_solid(b)?))])
}

fn cylinder_seam_with_feature_vertex() -> Result<(), Box<dyn Error>> {
    use solidcore::primitive::api_primitives::create_cylinder;
    use solidcore::surface::surface::SurfaceKind;
    use solidcore::topology::brep::seam_turn::turn_seam;
    let mut k = Kernel::default();
    let mut b = create_cylinder(&mut k, Point3::ZERO, 2., 4.)?;
    let top = b.faces().ids().find(|&f| all_vertices_at(&b, f, |p| p.z == 4.)).ok_or("missing cylinder cap")?;
    let cut = Curve::from(BSplineCurve::create_line_segment(3, Point3::new(2., 0., 4.), Point3::new(0., 2., 4.))?);
    split_support(&mut k, &mut b, top, cut)?;
    let wall = b.faces().ids().find(|&f| b.face(f).is_ok_and(|v|
        matches!(v.surface.as_ref().map(Surface::kind), Some(SurfaceKind::Cone(_))))).ok_or("missing cylinder wall")?;
    let was = b.face(wall)?.surface.clone().ok_or("missing cylinder support")?;
    let SurfaceKind::Cone(c) = was.kind() else { return Err("expected a cylinder".into()); };
    let actual = c.rev().position();
    let opposite = Axis2Placement::new(actual.origin(), -actual.x_axis(), -actual.y_axis());
    let mut turned = was.clone();
    turned.transform(&k, &Axis2Placement::from_to(actual, &opposite), None)?;
    turn_seam(&mut k, &mut b, wall, turned)?;
    let mut values = Vec::from(measure_seam_body(&mut k, &mut b)?);
    values.push(f64::from(u8::from(has_support_divider(&k, &b, Point3::new(1., 1., 4.)))));
    turn_seam(&mut k, &mut b, wall, was)?;
    values.extend(measure_seam_body(&mut k, &mut b)?);
    print!("chain-cylinder-retained-joint");
    for value in values { print!("\t{value:.17e}"); }
    println!();
    Ok(())
}

fn rounded_cylinder_seam_cases() -> Result<(), Box<dyn Error>> {
    use solidcore::primitive::api_primitives::create_cylinder;
    use solidcore::surface::surface::SurfaceKind;
    use solidcore::topology::brep::seam_turn::turn_seam;
    for (key, phase, turn_before_round) in [
        ("chain-cylinder-seam-after-round", -1.1_f64, false),
        ("chain-cylinder-turn-round-restore", 0.37, true),
    ] {
        let mut k = Kernel::default();
        let mut b = create_cylinder(&mut k, Point3::ZERO, 3., 4.)?;
        let find_wall = |b: &Brep| b.faces().ids().find(|&f| b.face(f).is_ok_and(|v|
            matches!(v.surface.as_ref().map(Surface::kind), Some(SurfaceKind::Cone(c)) if c.is_cylinder())))
            .ok_or("missing cylindrical wall");
        let wall = find_wall(&b)?;
        let original = b.face(wall)?.surface.clone().ok_or("missing cylindrical support")?;
        let SurfaceKind::Cone(c) = original.kind() else { return Err("expected a cylinder".into()); };
        let frame = c.rev().position();
        let (sin, cos) = phase.sin_cos();
        let x = frame.x_axis() * cos + frame.y_axis() * sin;
        let phase_frame = Axis2Placement::new(frame.origin(), x, frame.z_axis().cross(x));
        let mut placed = original.clone();
        placed.transform(&k, &Axis2Placement::from_to(frame, &phase_frame), None)?;
        if turn_before_round {
            turn_seam(&mut k, &mut b, wall, placed.clone())?;
        }
        let rim = b.edges().ids().find(|&id| edge::is_closed(&b, id).unwrap_or(false) &&
            edge::start_vertex(&b, id).ok().flatten().is_some_and(|v|
                b.vertex(v).is_ok_and(|p| (p.point.z - 4.).abs() < TOL))).ok_or("missing top rim")?;
        fillet_edges(&mut k, &mut b, &[rim], 0.5, 1, 1, 1.)
            .map_err(|error| format!("{key}: round failed: {error:?}"))?;
        let wall = find_wall(&b)?;
        if !turn_before_round {
            turn_seam(&mut k, &mut b, wall, placed)?;
        }
        let q = 0.5 / 2_f64.sqrt();
        let (ts, tc) = if turn_before_round { (sin, cos) } else { (0., 1.) };
        let torus_seam = Point3::new((2.5 + q) * tc, (2.5 + q) * ts, 3.5 + q);
        let seam_present = |k: &Kernel, b: &Brep, point| f64::from(u8::from(has_support_divider(k, b, point)));
        let mut values = Vec::from(measure_seam_body(&mut k, &mut b)?);
        values.extend([seam_present(&k, &b, Point3::new(3. * cos, 3. * sin, 2.)), seam_present(&k, &b, torus_seam)]);
        turn_seam(&mut k, &mut b, wall, original)?;
        values.extend(measure_seam_body(&mut k, &mut b)?);
        values.extend([seam_present(&k, &b, Point3::new(3., 0., 2.)), seam_present(&k, &b, torus_seam)]);
        print!("{key}");
        for value in values { print!("\t{value:.17e}"); }
        println!();
    }
    Ok(())
}

fn cylinder_seam_at_pocket() -> Result<(), Box<dyn Error>> {
    use solidcore::boolean::api_brep::boolean_difference;
    use solidcore::primitive::api_primitives::{create_cylinder, create_cylindrical_box};
    use solidcore::surface::surface::SurfaceKind;
    use solidcore::topology::brep::seam_turn::turn_seam;
    for (key, phase, pockets) in [
        ("chain-cylinder-pocket-wrap", std::f64::consts::PI * 1.5, &[(1.0, 3.0)][..]),
        ("chain-cylinder-pocket-stay", 0.25_f64, &[(1.0, 3.0)][..]),
        ("chain-cylinder-pocket-crossing", std::f64::consts::PI * 0.75, &[(1.0, 3.0)][..]),
        ("chain-cylinder-pockets-crossing", std::f64::consts::PI * 0.75, &[(0.5, 1.25), (2.5, 3.25)][..]),
        ("chain-cylinder-pocket-first-side", std::f64::consts::FRAC_PI_2, &[(1.0, 3.0)][..]),
        ("chain-cylinder-pocket-last-side", std::f64::consts::PI, &[(1.0, 3.0)][..]),
    ] {
        let mut k = Kernel::default();
        let mut b = create_cylinder(&mut k, Point3::ZERO, 3., 4.)?;
        for &(low, high) in pockets {
            let tool = create_cylindrical_box(&mut k, Point3::new(0., 0., low), high - low, 2., 4., 90., 180.)?;
            b = boolean_difference(&mut k, b, tool)?;
        }
        let wall = b.faces().ids().find(|&f| b.face(f).is_ok_and(|v|
            matches!(v.surface.as_ref().map(Surface::kind), Some(SurfaceKind::Cone(c)) if
                c.is_cylinder() && (c.radius(0.) - 3.).abs() < TOL))).ok_or("missing outer cylinder")?;
        let original = b.face(wall)?.surface.clone().ok_or("missing outer support")?;
        let SurfaceKind::Cone(c) = original.kind() else { return Err("expected a cylinder".into()); };
        let frame = c.rev().position();
        let (sin, cos) = phase.sin_cos();
        let x = frame.x_axis() * cos + frame.y_axis() * sin;
        let phased = Axis2Placement::new(frame.origin(), x, frame.z_axis().cross(x));
        let mut turned = original.clone();
        turned.transform(&k, &Axis2Placement::from_to(frame, &phased), None)?;
        turn_seam(&mut k, &mut b, wall, turned)?;
        let mut values = Vec::from(measure_seam_body(&mut k, &mut b)?);
        let corner = Point3::new(0., 3., (pockets[0].0 + pockets[0].1) / 2.);
        values.extend([
            f64::from(u8::from(has_support_divider(&k, &b, Point3::new(3. * x.x, 3. * x.y, 0.25)))),
            f64::from(u8::from(has_support_divider(&k, &b, corner))),
        ]);
        let bands = [2., 3.5, 0.875, 2.875].map(|z|
            f64::from(u8::from(has_support_divider(&k, &b, Point3::new(3. * x.x, 3. * x.y, z)))));
        let probe = Point3::new(3. * x.x, 3. * x.y, 2.);
        let mut distinct_faces = 0;
        for e in b.edge_list().to_vec() {
            if solidcore::query::api_queries::edge_closest_point(&k, &b, e, probe)
                .is_ok_and(|hit| hit.closest.distance < TOL) {
                distinct_faces = edge::faces(&b, e, None)?.len();
                break;
            }
        }
        turn_seam(&mut k, &mut b, wall, original)?;
        values.extend(measure_seam_body(&mut k, &mut b)?);
        values.extend([
            f64::from(u8::from(has_support_divider(&k, &b, Point3::new(3., 0., 2.)))),
            f64::from(u8::from(has_support_divider(&k, &b, corner))),
        ]);
        values.extend(bands);
        values.push(distinct_faces as f64);
        print!("{key}");
        for value in values { print!("\t{value:.17e}"); }
        println!();
    }
    Ok(())
}

fn open_round_on_cylinder_opening() -> Result<(), Box<dyn Error>> {
    use solidcore::boolean::api_brep::boolean_union;
    use solidcore::primitive::api_primitives::{create_cylinder, create_cylindrical_box};
    for (key, radius) in [("cylinder-opening-round", 0.35), ("cylinder-opening-round-large", 0.6)] {
        let mut k = Kernel::default();
        let cylinder = create_cylinder(&mut k, Point3::ZERO, 3., 4.)?;
        let shelf = create_cylindrical_box(&mut k, Point3::new(0., 0., 1.), 2., 2., 5., 90., 180.)?;
        let mut body = boolean_union(&mut k, cylinder, shelf)?;
        let find = |k: &Kernel, b: &Brep, p: Point3| b.edges().ids().find(|&e|
            solidcore::query::api_queries::edge_closest_point(k, b, e, p).is_ok_and(|hit| hit.closest.distance < TOL))
            .ok_or("missing opening edge");
        let diagonal = 2_f64.sqrt();
        let station = |r: f64, z| Point3::new(-r / diagonal, r / diagonal, z);
        let guide = find(&k, &body, station(3., 3.))?;
        let before = brep_volume_default(&k, &mut body, 1e-8)?;
        fillet_edges(&mut k, &mut body, &[guide], radius, 1, 1, 1.)
            .map_err(|error| format!("{key}: open round: {error:?}"))?;
        let mut values = Vec::from(measure_seam_body(&mut k, &mut body)?);
        for point in [station(3., 3. + radius), station(3. + radius, 3.)] {
            let edge = find(&k, &body, point)?;
            values.push(edge::faces(&body, edge, None)?.len() as f64);
        }
        values.push(before);
        print!("{key}");
        for value in values { print!("\t{value:.17e}"); }
        println!();
    }
    Ok(())
}

fn open_round_across_opening_seam() -> Result<(), Box<dyn Error>> {
    use solidcore::boolean::api_brep::boolean_union;
    use solidcore::primitive::api_primitives::{create_cylinder, create_cylindrical_box};
    use solidcore::surface::surface::SurfaceKind;
    use solidcore::topology::brep::seam_turn::turn_seam;
    for (key, angles) in [
        ("cylinder-opening-round-across-seam", &[110.][..]),
        ("cylinder-opening-round-across-seam-both", &[160., 110.][..]),
    ] {
        let mut k = Kernel::default();
        let cylinder = create_cylinder(&mut k, Point3::ZERO, 3., 4.)?;
        let shelf = create_cylindrical_box(&mut k, Point3::new(0., 0., 1.), 2., 2., 5., 90., 180.)?;
        let mut body = boolean_union(&mut k, cylinder, shelf)?;
        let wall = body.faces().ids().find(|&f| body.face(f).is_ok_and(|v|
            matches!(v.surface.as_ref().map(Surface::kind), Some(SurfaceKind::Cone(c)) if
                c.is_cylinder() && (c.radius(0.) - 3.).abs() < TOL))).ok_or("missing wall beside the shelf")?;
        let mut support = body.face(wall)?.surface.clone().ok_or("missing cylindrical support")?;
        let SurfaceKind::Cone(c) = support.kind() else { return Err("expected a cylinder".into()); };
        let frame = *c.rev().position();
        let x = Vec3::new(-1. / 2_f64.sqrt(), 1. / 2_f64.sqrt(), 0.);
        let phased = Axis2Placement::new(frame.origin(), x, frame.z_axis().cross(x));
        support.transform(&k, &Axis2Placement::from_to(&frame, &phased), None)?;
        turn_seam(&mut k, &mut body, wall, support)?;
        let find = |k: &Kernel, b: &Brep, p: Point3| b.edges().ids().find(|&e|
            solidcore::query::api_queries::edge_closest_point(k, b, e, p).is_ok_and(|hit| hit.closest.distance < TOL))
            .ok_or("missing shelf rail");
        let picked: Vec<_> = angles.iter().map(|&a| find(&k, &body, polar(3., a, 3.))).collect::<Result<_, _>>()?;
        let radius = 0.35;
        let before = brep_volume_default(&k, &mut body, 1e-8)?;
        fillet_edges(&mut k, &mut body, &picked, radius, 1, 1, 1.)
            .map_err(|error| format!("{key}: open round: {error:?}"))?;
        let mut values = Vec::from(measure_seam_body(&mut k, &mut body)?);
        values.push(before);
        for (r, z) in [(3., 3. + radius), (3. + radius, 3.)] {
            for a in [110., 160.] {
                let edge = find(&k, &body, polar(r, a, z))?;
                values.push(edge::faces(&body, edge, None)?.len() as f64);
            }
        }
        for z in [0.5, 2., 3.8] {
            values.push(f64::from(u8::from(has_support_divider(&k, &body, polar(3., 135., z)))));
        }
        print!("{key}");
        for value in values { print!("\t{value:.17e}"); }
        println!();
    }
    Ok(())
}

fn split_support_chain_cases() -> Result<(), Box<dyn Error>> {
    for (key, end_x, wall_also, swap_top, reverse) in [
        ("chain-support-seam", 1.2, false, false, false),
        ("chain-opposed-support-chart", 1.2, false, true, true),
        ("chain-both-support-seams", 1.2, true, false, false),
        ("chain-skew-support-seam", 2., false, false, false),
    ] {
        let mut k = Kernel::default();
        let mut body = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
        let top = body.faces().ids().find(|&id| all_vertices_at(&body, id, |p| p.z == 1.))
            .ok_or("missing upper support")?;
        let top_cut = Curve::from(BSplineCurve::create_line_segment(3,
            Point3::new(1.2, 0., 1.), Point3::new(end_x, 2., 1.))?);
        let other_top = split_support(&mut k, &mut body, top, top_cut)?;
        if swap_top {
            with_kernel_callbacks(&mut k, &mut body, |k, b, env| face_edit::swap_uv_with_notifications(k, b, other_top, env))?;
        }
        if wall_also {
            let wall = body.faces().ids().find(|&id| all_vertices_at(&body, id, |p| p.y == 0.))
                .ok_or("missing side support")?;
            let wall_cut = Curve::from(BSplineCurve::create_line_segment(3, Point3::new(1.2, 0., 0.), Point3::new(1.2, 0., 1.))?);
            split_support(&mut k, &mut body, wall, wall_cut)?;
        }
        let mut guides = [
            retrace::edge_at(&k, &body, Point3::new(0.6, 0., 1.))?,
            retrace::edge_at(&k, &body, Point3::new(2.1, 0., 1.))?,
        ];
        let labels = solidcore::blend::blend_refusal::chains_among(&k, &mut body, &guides, 0.001)?;
        if reverse {
            guides.reverse();
        }
        let built = fillet_edges(&mut k, &mut body, &guides, RADIUS, 1, 1, 1.);
        let mut extra = vec![f64::from(u8::from(labels[0] == labels[1]))];
        if built.is_ok() {
            let top = Point3::new(1.2 + (end_x - 1.2) * (2. + RADIUS) / 4., (2. + RADIUS) / 2., 1.);
            extra.push(f64::from(u8::from(has_support_divider(&k, &body, top))));
            if wall_also {
                let wall = Point3::new(1.2, 0., (1. - RADIUS) / 2.);
                extra.push(f64::from(u8::from(has_support_divider(&k, &body, wall))));
            }
        }
        report_chain(key, &mut k, &mut body, built, &[1.2], &extra)?;
    }
    Ok(())
}

fn all_vertices_at(body: &Brep, id: FaceId, condition: impl Fn(Point3) -> bool) -> bool {
    face::vertices(body, id, None, false, None).is_ok_and(|vertices|
        !vertices.is_empty() && vertices.iter().all(|&v| body.vertex(v).is_ok_and(|v| condition(v.point))))
}

fn has_support_divider(k: &Kernel, body: &Brep, point: Point3) -> bool {
    body.edges().ids().any(|id| solidcore::query::api_queries::edge_closest_point(k, body, id, point)
        .is_ok_and(|hit| hit.closest.distance < TOL))
}

fn connected_chain_cases() -> Result<(), Box<dyn Error>> {
    for (key, cuts, reverse, include_other, rolled) in [
        ("chain-two", &[1.2][..], false, false, false),
        ("chain-three-reversed", &[0.6, 2.1][..], true, false, false),
        ("chain-and-apart", &[1.2][..], false, true, false),
        ("chain-rolled-strip", &[1.2][..], false, false, true),
    ] {
        let mut k = Kernel::default();
        let mut body = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
        if rolled {
            split_top(&mut k, &mut body, 0.18, 0.18)?;
        }
        body.set_editing_enabled(true);
        let mut previous = 0.0;
        for &x in cuts {
            let guide = retrace::edge_at(&k, &body, Point3::new((previous + 3.) / 2., 0., 1.))?;
            let curve = edge::curve(&body, guide)?.ok_or("missing chain curve")?;
            let ivl = edge::interval(&body, guide)?;
            let a = curve.evaluate_point(&k, ivl.min())?.x;
            let b = curve.evaluate_point(&k, ivl.max())?.x;
            let t = ivl.evaluate((x - a) / (b - a));
            with_kernel_callbacks(&mut k, &mut body, |k, b, env| {
                let serial = b.notify_serial().expect("callback scope assigns the body serial");
                p9::make_vertex_split_edge(k, b, guide, t, env, &|id, kind| ObjectRef {
                    key: p3::topology_ref(serial, EntityRef::Edge(id)).key, type_code: kind,
                })
            })?.edges.ok_or_else(|| format!("{key}: missing split guide children at {x} ({t})"))?;
            previous = x;
        }
        let mut ends = vec![0.];
        ends.extend(cuts);
        ends.push(3.);
        let mut guides = ends.windows(2).map(|x| retrace::edge_at(&k, &body, Point3::new((x[0] + x[1]) / 2., 0., 1.)))
            .collect::<Result<Vec<_>, _>>()?;
        let labels = solidcore::blend::blend_refusal::chains_among(&k, &mut body, &guides, 0.001)?;
        if labels.iter().any(|label| *label != labels[0]) {
            return Err(format!("{key}: native guide pieces are not one tangent chain").into());
        }
        if reverse {
            guides.reverse();
        }
        if include_other {
            guides.insert(1, retrace::edge_at(&k, &body, Point3::new(1.5, 2., 0.))?);
        }
        let built = fillet_edges(&mut k, &mut body, &guides, RADIUS, 1, 1, 1.);
        report_chain(key, &mut k, &mut body, built, cuts, &[])?;
    }
    Ok(())
}

fn report_chain(key: &str, k: &mut Kernel, body: &mut Brep, built: solidcore::Result<()>, cuts: &[f64], extra: &[f64])
    -> Result<(), Box<dyn Error>> {
    let mut values = vec![f64::from(u8::from(built.is_ok()))];
    if built.is_ok() {
        body.refresh_cached_topology();
        values.extend([body.face_list().len() as f64, body.edge_list().len() as f64, body.vertex_list().len() as f64,
            brep_area(k, body, 1e-8)?, brep_volume_default(k, body, 1e-8)?,
            f64::from(u8::from(is_manifold_solid(body)?))]);
        let diagonal = RADIUS / 2.0_f64.sqrt();
        for x in cuts {
            let point = Point3::new(*x, RADIUS - diagonal, 1. - RADIUS + diagonal);
            values.push(f64::from(u8::from(retrace::edge_at(k, body, point).is_ok())));
        }
    } else if let Err(error) = built {
        eprintln!("{key}: {error:?}");
    }
    values.extend(extra);
    print!("{key}");
    for v in values { print!("\t{v:.17e}"); }
    println!();
    Ok(())
}

fn batch_cases() -> Result<(), Box<dyn Error>> {
    for (key, width, apart) in [
        ("batch-apart", 2., true),
        ("batch-beside-clear", 2., false),
        ("batch-beside-overlap", 0.6, false),
    ] {
        let mut k = Kernel::default();
        let mut body = create_box(&mut k, Point3::ZERO, 3., width, 1.)?;
        let (first, _, _, _) = split_top(&mut k, &mut body, 0.18, 0.18)?;
        if apart {
            let bottom = body.faces().ids().find(|&id| face::vertices(&body, id, None, false, None)
                .is_ok_and(|vv| !vv.is_empty() && vv.iter().all(|&v| body.vertex(v).is_ok_and(|v| v.point.z == 0.))))
                .ok_or("missing bottom support")?;
            split_support(&mut k, &mut body, bottom, Curve::from(BSplineCurve::create_line_segment(3,
                Point3::new(0., width - 0.18, 0.), Point3::new(3., width - 0.18, 0.))?))?;
        }
        let second = retrace::edge_at(&k, &body, Point3::new(1.5, width, if apart { 0. } else { 1. }))?;
        let built = fillet_edges(&mut k, &mut body, &[first, second], RADIUS, 1, 1, 1.);
        report_batch(key, &mut k, &mut body, built, key != "batch-beside-overlap")?;
    }
    let mut k = Kernel::default();
    let (mut body, guide, _, _, _) = split_sector_cap(&mut k)?;
    let other = retrace::edge_at(&k, &body, polar(2., 45., 0.))?;
    let built = fillet_edges(&mut k, &mut body, &[guide, other], RADIUS, 1, 1, 1.);
    report_batch("batch-sampled-cap-contact", &mut k, &mut body, built, false)
}

fn report_batch(key: &str, k: &mut Kernel, body: &mut Brep, built: solidcore::Result<()>, should_build: bool)
    -> Result<(), Box<dyn Error>> {
    if built.is_ok() != should_build {
        return Err(format!("{key}: unexpected native batch result {built:?}").into());
    }
    let mut values = vec![f64::from(u8::from(built.is_ok()))];
    if built.is_ok() {
        body.refresh_cached_topology();
        values.extend([body.face_list().len() as f64, body.edge_list().len() as f64, body.vertex_list().len() as f64,
            brep_area(k, body, 1e-8)?, brep_volume_default(k, body, 1e-8)?,
            f64::from(u8::from(is_manifold_solid(body)?))]);
    } else if let Err(error) = built {
        eprintln!("{key}: {error:?}");
    }
    print!("{key}");
    for v in values { print!("\t{v:.17e}"); }
    println!();
    Ok(())
}

fn split_sector_cap(k: &mut Kernel) -> Result<(Brep, EdgeId, EdgeId, FaceId, FaceId), Box<dyn Error>> {
    let mut body = create_partial_cylinder(k, Point3::ZERO, 2., 3., 0., 90.)?;
    let guide = retrace::edge_at(k, &body, polar(2., 45., 3.))?;
    let cap = edge::faces(&body, guide, None)?.into_iter().find(|&id|
        face::vertices(&body, id, None, false, None).is_ok_and(|vv|
            !vv.is_empty() && vv.iter().all(|&v| body.vertex(v).is_ok_and(|v| v.point.z == 3.))))
        .ok_or("missing curved guide cap")?;
    let new = split_support(k, &mut body, cap, Curve::from(create_arc(Point3::new(0., 0., 3.), 1.8, 0., 90.)?))?;
    let seam = retrace::edge_at(k, &body, polar(1.8, 45., 3.))?;
    let (near, far) = if edge::faces(&body, guide, None)?.contains(&cap) { (cap, new) } else { (new, cap) };
    Ok((body, guide, seam, near, far))
}

// Stage the section solver and the production UV classifier used by the executive's
// private rails_wholly_past probe. Preserve the same station order and chart switches.
fn sampled_cases() -> Result<(), Box<dyn Error>> {
    for (key, start, end, opposite) in [
        ("sampled-skew", 0.12, 0.25, false),
        ("sampled-opposed", 0.12, 0.25, true),
        ("sampled-partial", 0.12, 0.52, false),
        ("sampled-curved-guide", 0., 0., false),
    ] {
        let mut k = Kernel::default();
        let curved = key == "sampled-curved-guide";
        let (mut body, guide, seam, near, far) = if curved {
            split_sector_cap(&mut k)?
        } else {
            let mut body = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
            let (guide, seam, near, far) = split_top(&mut k, &mut body, start, end)?;
            (body, guide, seam, near, far)
        };
        if opposite {
            with_kernel_callbacks(&mut k, &mut body, |k, b, env| face_edit::swap_uv_with_notifications(k, b, far, env))?;
        }
        let guide_use = edge::edgeuses(&body, guide, None, None)?.into_iter()
            .find(|&id| eu::face(&body, id).ok().flatten() == Some(near)).ok_or("missing guide use")?;
        let mut pseudo = FilletBrep::new();
        let mut ops = ConstantRadiusFs::from_edgeuse(&k, &mut body, &mut pseudo, FilletSolverId(0),
            TOL, 0.01, 0.001, RADIUS, RADIUS, guide_use)?;
        let other = eu::face(&body, ops.solver.edgeuses[1].ok_or("missing other use")?)?.ok_or("missing other face")?;
        let offset = ops.solver.surface(0)?.ok_or("missing original offset")?.surface.offset_distance();
        let other_offset = ops.solver.surface(1)?.ok_or("missing wall offset")?.surface.offset_distance();
        let closed = tangent_rollover_supports(&k, &mut body, guide, [near, other], [offset, other_offset], 0.001)?;
        let (tangent, reversed) = solidcore::blend::fillet_solver::p1::test_manifold_tangent_rollover(&k, &mut body, seam, 0.001)?;
        if !tangent || reversed != opposite || closed.is_some() == curved ||
            closed.is_some_and(|choices| choices.iter().any(Option::is_some)) {
            return Err(format!("{key}: unexpected closed section or seam").into());
        }
        let original = sample_contacts(&k, &mut body, &mut ops, guide, near)?;
        let fully_off = original.iter().all(|(on, _)| !on);
        let mut row = vec![f64::from(u8::from(fully_off)), f64::from(u8::from(reversed))];
        row.extend(original.iter().map(|(on, _)| f64::from(u8::from(*on))));
        if fully_off {
            let mut next = solidcore::topology::face::p2::surface(&body, far)?.ok_or("missing rolled support")?.clone_for_evaluation()?;
            next.set_owner(None);
            let signed = if reversed { -offset } else { offset };
            let mut replacement = OffsetSurface::new(&k, signed, next, SurfaceId::Face(far), SS_UNKNOWN)?;
            replacement.surface.set_allow_extension(true);
            if reversed {
                ops.solver.orientations[0] *= -1.;
            }
            ops.solver.set_surface(0, Some(OffsetSurfaceSlot { key: 3, surface: replacement }))?;
            let carried = sample_contacts(&k, &mut body, &mut ops, guide, far)?;
            if !carried.iter().all(|(on, _)| *on) {
                return Err(format!("{key}: the recast section left its destination").into());
            }
            for (_, point) in carried {
                row.extend([point.x, point.y, point.z]);
            }
        }
        print!("{key}");
        for v in row { print!("\t{v:.17e}"); }
        println!();
    }
    Ok(())
}

fn sample_contacts(k: &Kernel, body: &mut Brep, ops: &mut ConstantRadiusFs, guide: EdgeId, face: FaceId)
    -> Result<Vec<(bool, Point3)>, Box<dyn Error>> {
    let domains = [0, 1].map(|i| ops.solver.surface(i).ok().flatten().expect("two verified surfaces")
        .surface.base_surface().natural_uv_domain_with_nurb(k));
    let [a, b] = domains;
    let domains = [a?, b?];
    let mut uv = domains.map(|domain| domain.mid());
    let curve = edge::evaluation_curve(body, guide)?.ok_or("missing guide curve")?;
    let interval = edge::interval(body, guide)?;
    let mut out = Vec::with_capacity(17);
    for i in 0..=16 {
        let t = interval.evaluate(f64::from(i) / 16.);
        let jet = curve.evaluate(k, t, 1, i != 16, false)?;
        let mut section = TsectPnt::default();
        if !FilletSolver::point_on_plane_solve(ops, k, Some(body), jet[0], jet[1].unitize()?,
            &domains[0], &domains[1], uv[0], uv[1], &mut section)? {
            return Err(format!("native station {i} did not solve").into());
        }
        uv = [section.uv_pos(SrfIndex::First), section.uv_pos(SrfIndex::Second)];
        let mut class = PointClassification::<EntityRef>::new(body.tolerance());
        point_classify(k, body, face, uv[0], &mut class, PointClassifyOptions {
            src_zone_tol_3d: body.tolerance(), do_boundary_intersections: true, use_uv_classification: true,
            ..PointClassifyOptions::default()
        })?;
        let contact = ops.solver.surface(0)?.ok_or("missing section support")?.surface.base_surface().evaluate_point(k, uv[0])?;
        out.push((!matches!(class.point_class(), PointClassType::Unknown | PointClassType::Nothing), contact));
    }
    out.sort_by(|a, b| a.1.x.total_cmp(&b.1.x));
    Ok(out)
}

fn clearance_cases() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let body = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
    let cap = body.faces().ids().find(|&id| face::vertices(&body, id, None, false, None)
        .is_ok_and(|vv| !vv.is_empty() && vv.iter().all(|&v| body.vertex(v).is_ok_and(|v| v.point.z == 1.))))
        .ok_or("missing clearance cap")?;
    let mut neighbors = Vec::new();
    for edge in face::edges(&body, cap, None, false, None)? {
        neighbors.extend(edge::faces(&body, edge, None)?.into_iter().filter(|&id| id != cap));
    }
    let gap = 3. * body.tolerance().max(TOL);
    // The range is divided into 32 equal lines. Each one's midpoint and half-length
    // are a ball enclosing that piece, so the native point bounds prove a whole rail.
    for (key, start) in [("clearance-interior", 0.4), ("clearance-cap-touch", 0.)] {
        let mut clear = true;
        for i in 0..32 {
            let half = (2.6 - start) / 64.;
            let center = Point3::new(start + (2. * f64::from(i) + 1.) * half, 1., 1.);
            for &n in &neighbors {
                if face_distance_lower_bound(&k, &body, n, center, half + gap * 2.)? - half <= gap {
                    clear = false;
                }
            }
        }
        println!("{key}\t{}", u8::from(clear));
    }
    Ok(())
}

// Adapted from the full_length_rollover_builds regression in solidcore-ops/tests/tangent_rollover.rs.
fn concave_step_cases() -> Result<(), Box<dyn Error>> {
    for (key, width, rim, radius) in [
        ("concave-step-near", 3., 2., 1.1), ("concave-step-medium", 3., 2., 1.5),
        ("concave-step-equal-radii", 3., 2., 2.), ("concave-step-wide", 3., 2., 3.),
        ("concave-step-small-rim", 2., 1., 2.),
    ] {
        let mut k = Kernel::default();
        let height = 10.;
        let flat = width - rim;
        let line = |ax, ay, bx, by| BSplineCurve::create_line_segment(3, Point3::new(ax, ay, 0.), Point3::new(bx, by, 0.))
            .map(Curve::from);
        let profile = [
            line(-10., -5., width, -5.)?,
            line(width, -5., width, -rim)?,
            Curve::from(create_arc(Point3::new(flat, -rim, 0.), rim, 0., 90.)?),
            line(flat, 0., 0., 0.)?,
            line(0., 0., 0., 5.)?,
            line(0., 5., -10., 5.)?,
            line(-10., 5., -10., -5.)?,
        ];
        let curves: Vec<_> = profile.iter().map(Some).collect();
        let mut body = create_linear_sweep(&mut k, &curves, Vec3::new(0., 0., 1.), height, true)?;
        let middle = height / 2.;
        let guide = retrace::edge_at(&k, &body, Point3::new(0., 0., middle))?;
        let seam_point = Point3::new(flat, 0., middle);
        retrace::edge_at(&k, &body, seam_point)?;
        let source_volume = brep_volume_default(&k, &mut body, 1e-8)?;
        fillet_edges(&mut k, &mut body, &[guide], radius, 1, 1, 1.)
            .map_err(|error| format!("{key}: native whole rollover {error:?}"))?;
        body.refresh_cached_topology();
        if retrace::edge_at(&k, &body, seam_point).is_ok() {
            return Err(format!("{key}: the original strip was not consumed").into());
        }
        let center_y = ((radius + rim).powi(2) - (radius - flat).powi(2)).sqrt() - rim;
        let radial = rim / (rim + radius);
        let contacts = [Point3::new(0., center_y, middle),
            Point3::new(flat + radial * (radius - flat), -rim + radial * (center_y + rim), middle)];
        let mut values = vec![source_volume, body.face_list().len() as f64, body.edge_list().len() as f64,
            body.vertex_list().len() as f64, brep_area(&k, &mut body, 1e-8)?, brep_volume_default(&k, &mut body, 1e-8)?,
            f64::from(u8::from(is_manifold_solid(&body)?))];
        for p in contacts {
            let rail = retrace::edge_at(&k, &body, p)?;
            let q = edge::curve(&body, rail)?.ok_or("missing contact rail curve")?
                .evaluate_point(&k, edge::interval(&body, rail)?.mid())?;
            values.extend([q.x, q.y, q.z]);
        }
        print!("{key}");
        for value in values { print!("\t{value:.17e}"); }
        println!();
    }
    Ok(())
}

fn closed_dual_cylinder_cases() -> Result<(), Box<dyn Error>> {
    let origin = Point3::ZERO;
    let second_axis = Point3::new(3., 0., 0.);
    let cylinder_radius = 3.;
    let round_radius = 0.6;
    let height = 3.;
    let middle = height / 2.;
    let guide_point = polar(cylinder_radius, 60., middle);
    for (key, both) in [("dual-solid-one", false), ("dual-solid-two", true)] {
        let mut k = Kernel::default();
        let mut profile = vec![
            Curve::from(create_arc(origin, cylinder_radius, -60., 57.)?),
            Curve::from(create_arc(origin, cylinder_radius, 57., 60.)?),
        ];
        if both {
            profile.push(Curve::from(create_arc(second_axis, cylinder_radius, 120., 123.)?));
        }
        profile.push(Curve::from(create_arc(second_axis, cylinder_radius, if both { 123. } else { 120. }, 240.)?));
        let curves: Vec<_> = profile.iter().map(Some).collect();
        let mut body = create_linear_sweep(&mut k, &curves, Vec3::new(0., 0., 1.), height, true)?;
        let guide = retrace::edge_at(&k, &body, guide_point)?;
        let first_seam = polar(cylinder_radius, 57., middle);
        let second_seam = second_axis + polar(cylinder_radius, 123., middle);
        retrace::edge_at(&k, &body, first_seam)?;
        if both {
            retrace::edge_at(&k, &body, second_seam)?;
        }
        let mut values = vec![brep_volume_default(&k, &mut body, 1e-8)?];
        fillet_edges(&mut k, &mut body, &[guide], round_radius, 1, 1, 1.)
            .map_err(|error| format!("{key}: native full insertion {error:?}"))?;
        body.refresh_cached_topology();
        if retrace::edge_at(&k, &body, first_seam).is_ok() ||
            both && retrace::edge_at(&k, &body, second_seam).is_ok() {
            return Err(format!("{key}: the old support division survived its rollover").into());
        }
        values.extend([body.face_list().len() as f64, body.edge_list().len() as f64, body.vertex_list().len() as f64,
            brep_area(&k, &mut body, 1e-8)?, brep_volume_default(&k, &mut body, 1e-8)?,
            f64::from(u8::from(is_manifold_solid(&body)?))]);
        let offset = cylinder_radius - round_radius;
        let scale = cylinder_radius / offset;
        let x = 1.5 * scale;
        let y = (offset * offset - 1.5 * 1.5).sqrt() * scale;
        for x in [x, 3. - x] {
            let contact = Point3::new(x, y, middle);
            let rail = retrace::edge_at(&k, &body, contact)?;
            let q = edge::curve(&body, rail)?.ok_or("missing contact rail curve")?
                .evaluate_point(&k, edge::interval(&body, rail)?.mid())?;
            values.extend([q.x, q.y, q.z]);
        }
        print!("{key}");
        for value in values { print!("\t{value:.17e}"); }
        println!();
    }
    Ok(())
}

fn cylindrical_cases() -> Result<(), Box<dyn Error>> {
    for (key, seam_angle, radius) in [
        ("plane-cylinder-roll", 1.0, 0.8), ("plane-cylinder-on", 12.0, 0.8), ("plane-cylinder-no-center", 1.0, 6.0),
        ("cylinders-roll", 57.0, 0.6), ("cylinders-on", 48.0, 0.6), ("cylinders-no-center", 57.0, 2.0),
    ] {
        let mut k = Kernel::default();
        let dual = key.starts_with("cylinders-");
        let source_radius = if dual { 3. } else { 10. };
        let guide_point = if dual { polar(source_radius, 60., 1.5) } else { Point3::new(10., 0., 1.5) };
        let seam_point = polar(source_radius, seam_angle, 1.5);
        let (body, guide, seam) = if dual {
            let a = cylinder_panel(&mut k, Point3::ZERO, source_radius, seam_angle, 60.)?;
            let b = cylinder_panel(&mut k, Point3::ZERO, source_radius, 30., seam_angle)?;
            let c = cylinder_panel(&mut k, Point3::new(3., 0., 0.), source_radius, 120., 150.)?;
            let shell = sew(&[&a, &b, &c], TOL)?.body;
            let guide = retrace::edge_at(&k, &shell.kernel(), guide_point)?;
            let seam = retrace::edge_at(&k, &shell.kernel(), seam_point)?;
            (shell, guide, seam)
        } else {
            let mut body = create_partial_cylinder(&mut k, Point3::ZERO, source_radius, 3., 0., 80.)?;
            let guide = retrace::edge_at(&k, &body, guide_point)?;
            let support = edge::faces(&body, guide, None)?.into_iter().find(|&id|
                solidcore::topology::face::p2::surface(&body, id).ok().flatten()
                    .is_some_and(|s| matches!(s.kind(), solidcore::surface::surface::SurfaceKind::Cone(_))))
                .ok_or("missing cylindrical guide support")?;
            let cut = Curve::from(BSplineCurve::create_line_segment(3,
                polar(source_radius, seam_angle, 0.), polar(source_radius, seam_angle, 3.))?);
            split_support(&mut k, &mut body, support, cut)?;
            let seam = retrace::edge_at(&k, &body, seam_point)?;
            (Body::from_kernel(body), guide, seam)
        };
        let mut body = body.kernel();
        let guide_faces = edge::faces(&body, guide, None)?;
        let seam_faces = edge::faces(&body, seam, None)?;
        let near = *guide_faces.iter().find(|id| seam_faces.contains(id)).ok_or("no shared near support")?;
        let far = *seam_faces.iter().find(|&&id| id != near).ok_or("no support beyond seam")?;
        let other = *guide_faces.iter().find(|&&id| id != near).ok_or("no opposite guide support")?;
        let offsets = if dual {
            // All three panels use outward natural normals on their cylinders. The selected
            // material side of the two circles is the lens interior.
            [-radius, -radius]
        } else {
            let uses = edge::edgeuses(&body, guide, None, None)?;
            let use_id = *uses.iter().find(|&&id| eu::face(&body, id).ok().flatten() == Some(near))
                .ok_or("missing cylindrical occurrence")?;
            let mut pseudo = FilletBrep::new();
            let solver = ConstantRadiusFs::from_edgeuse(&k, &mut body, &mut pseudo, FilletSolverId(0),
                TOL, 0.01, 0.001, radius, radius, use_id)?;
            [solver.solver.surface(0)?.ok_or("first offset missing")?.surface.offset_distance(),
                solver.solver.surface(1)?.ok_or("second offset missing")?.surface.offset_distance()]
        };
        let decision = tangent_rollover_supports(&k, &mut body, guide, [near, other], offsets, 0.001)?
            .ok_or_else(|| format!("{key}: no recognized section"))?;
        if let Some(change) = decision[0] {
            if change.face != far || change.edge != seam || !change.prismatic_beyond {
                return Err(format!("{key}: unexpected destination").into());
            }
        }
        if decision[0].is_some() != key.ends_with("-roll") || decision[1].is_some() {
            return Err(format!("{key}: unexpected support decision {decision:?}").into());
        }
        let seed = rolled_edge_point(&k, &mut body, near, far, guide_point, 0.001)?.ok_or("missing seam seed")?;
        let mut values = vec![f64::from(u8::from(decision[0].is_some())), f64::from(u8::from(decision[1].is_some())),
            f64::from(u8::from(decision[0].is_some_and(|r| r.opposite_normals))), seed.x, seed.y, seed.z];
        if key == "plane-cylinder-roll" {
            fillet_edges(&mut k, &mut body, &[guide], radius, 1, 1, 1.)
                .map_err(|error| format!("{key}: native full insertion {error:?}"))?;
            body.refresh_cached_topology();
            values.extend([body.face_list().len() as f64, body.edge_list().len() as f64, body.vertex_list().len() as f64,
                brep_area(&k, &mut body, 1e-8)?, brep_volume_default(&k, &mut body, 1e-8)?,
                f64::from(u8::from(is_manifold_solid(&body)?))]);
        }
        print!("{key}");
        for value in values { print!("\t{value:.17e}"); }
        println!();
    }
    Ok(())
}

fn polar(radius: f64, degrees: f64, z: f64) -> Point3 {
    let (sin, cos) = degrees.to_radians().sin_cos();
    Point3::new(radius * cos, radius * sin, z)
}

fn cylinder_panel(k: &mut Kernel, origin: Point3, radius: f64, start: f64, end: f64) -> solidcore::Result<Body> {
    let mut frame = Axis2Placement::default();
    frame.set_canonical(origin, Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.))?;
    let mut cylinder = Cone::create_canonical_cylinder(k, &frame, radius)?;
    cylinder.adjust_step_uv_domain(k, &Extent2d::from_bounds(start, 0., end, 3.))?;
    let (sheet, _) = sheet_on(k, Surface::from(cylinder), TOL)?;
    Ok(Body::from_kernel(sheet))
}

fn split_top(k: &mut Kernel, body: &mut Brep, y0: f64, y1: f64) -> Result<(EdgeId, EdgeId, FaceId, FaceId), Box<dyn Error>> {
    let mut top = None;
    for (id, _) in body.faces().iter() {
        let vv = face::vertices(body, id, None, false, None)?;
        if !vv.is_empty() && vv.iter().all(|&v| body.vertex(v).is_ok_and(|v| v.point.z == 1.)) {
            top = Some(id);
            break;
        }
    }
    let top = top.ok_or("missing top")?;
    let curve = Curve::from(BSplineCurve::create_line_segment(3, Point3::new(0., y0, 1.), Point3::new(3., y1, 1.))?);
    let new = split_support(k, body, top, curve)?;
    let guide = retrace::edge_at(k, body, Point3::new(1.5, 0., 1.))?;
    let seam = retrace::edge_at(k, body, Point3::new(1.5, (y0 + y1) / 2., 1.))?;
    let guide_faces = edge::faces(body, guide, None)?;
    let (near, far) = if guide_faces.contains(&top) { (top, new) } else { (new, top) };
    Ok((guide, seam, near, far))
}

fn split_support(k: &mut Kernel, body: &mut Brep, face: FaceId, curve: Curve) -> Result<FaceId, Box<dyn Error>> {
    body.set_editing_enabled(true);
    k.context.set_doing_boolean(true);
    let cut = with_kernel_callbacks(k, body, |k, b, env| merge_curves_on_surface(
        k, b, env, &|id, _| notify_ref(EntityRef::Edge(id)), face, TOL, &[curve], None, false));
    k.context.set_doing_boolean(false);
    let (parts, _) = cut?;
    let [new] = parts.as_slice() else { return Err("expected a single split support".into()); };
    Ok(*new)
}
