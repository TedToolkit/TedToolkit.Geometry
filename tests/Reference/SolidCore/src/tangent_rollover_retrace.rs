use solidcore::{
    Brep, EdgeId, FaceId, Kernel, Point3, Vec3,
    blend::{
        fillet_custom_solver::{OffsetSurface, SurfaceId},
        fillet_geom::p1::{FilletBrep, FilletSolverId},
        fillet_solver::p1::{FilletSolver, OffsetSurfaceSlot, test_manifold_tangent_rollover, test_side_edge_convexity},
        fillet_standard_solver::p1::ConstantRadiusFs,
    },
    curve::curve::Curve,
    error::EntityRef,
    intersect::surface_intersector::p1::{SrfIndex, TsectPnt},
    math::Point2,
    nurbs::{
        b_spline_curve::{BSplineCurve, KnotType},
        b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData},
    },
    primitive::api_primitives::create_box,
    surface::{offset_surface::SS_UNKNOWN, surface::Surface},
    topology::{
        brep::{p3::with_kernel_callbacks, p10::merge_curves_on_surface},
        edge, edgeuse::{p1 as eu, p2 as edge_sector}, face::{p1 as face_edit, p2 as face_surface, p4 as face}, loopuse::notify_ref,
    },
};
use std::error::Error;

const TOL: f64 = 1e-6;
const RADIUS: f64 = 0.35;

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| run().map_err(|error| error.to_string()))?
        .join().map_err(|_| "tangent rollover worker panicked")??;
    Ok(())
}

fn run() -> Result<(), Box<dyn Error>> {
    for (name, reverse_chart, reverse_direction) in [
        ("forward", false, false), ("opposed-normal", true, false), ("backward", false, true),
        ("curved-support", false, false),
    ] {
        retrace(name, reverse_chart, reverse_direction)?;
    }
    Ok(())
}

fn retrace(name: &str, reverse_chart: bool, reverse_direction: bool) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let mut body = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
    let (near, far, side) = split_top(&mut k, &mut body, reverse_direction)?;
    if reverse_chart {
        with_kernel_callbacks(&mut k, &mut body, |k, b, env| face_edit::swap_uv_with_notifications(k, b, far, env))?;
    }
    let (tangent, opposite) = test_manifold_tangent_rollover(&k, &mut body, side, 0.001)?;
    if !tangent || opposite != reverse_chart { return Err(format!("{name}: unexpected normals").into()); }
    let guide = edge_at(&k, &body, Point3::new(1.5, 0., 1.))?;
    let executive_use = edge::blend_edgeuse(&k, &mut body, guide)?.ok_or("the guide has no blend sector")?;
    let guide_convex = edge_sector::is_convex_radial_sector(&k, &mut body, executive_use, 10, false, 0.)?;
    let side_convex = test_side_edge_convexity(&k, &mut body, side, true)?;
    let guide_use = on_face(&body, guide, near)?;
    let side_use = on_face(&body, side, near)?;
    let mut pseudo = FilletBrep::new();
    let mut ops = ConstantRadiusFs::from_edgeuse(
        &k, &mut body, &mut pseudo, FilletSolverId(0), TOL, 0.01, 0.001, RADIUS, RADIUS, guide_use,
    )?;
    let mut contact = TsectPnt::default();
    let seed = edge::interval(&body, side)?.mid();
    let param = FilletSolver::rail_edgeuse_intersect(&mut ops, &k, &mut body, 0, side_use, seed, &mut contact)?
        .ok_or("missing crossing on the original supports")?;
    let saved = &ops.solver.surface(0)?.ok_or("missing original offset")?.surface;
    let distance = saved.offset_distance();
    let center = saved.surface.evaluate_point(&k, contact.uv_pos(SrfIndex::First))?;
    let first = saved.base_surface().evaluate_point(&k, contact.uv_pos(SrfIndex::First))?;
    let next_use = on_face(&body, side, far)?;
    let mut old_uv = contact.uv_pos(SrfIndex::First);
    if reverse_chart {
        std::mem::swap(&mut old_uv.x, &mut old_uv.y);
    }
    let mut new_surface = if name == "curved-support" {
        old_uv = Point2::new(first.x, 0.);
        curved_support()?
    } else {
        face_surface::surface(&body, far)?.ok_or("missing replacement support")?.clone_for_evaluation()?
    };
    new_surface.set_owner(None);
    // p5::Recovery substitutes the support and preserves the signed displacement at the seam.
    let signed = if opposite { -distance } else { distance };
    let mut replacement = OffsetSurface::new(&k, signed, new_surface, SurfaceId::Face(far), SS_UNKNOWN)?;
    replacement.surface.set_allow_extension(true);
    if opposite { ops.solver.orientations[0] *= -1.; }
    ops.solver.set_surface(0, Some(OffsetSurfaceSlot { key: 3, surface: replacement }))?;
    let first_base = ops.solver.surface(0)?.ok_or("missing new support")?.surface.base_surface();
    let second_base = ops.solver.surface(1)?.ok_or("missing paired support")?.surface.base_surface();
    let domains = [first_base.natural_uv_domain_with_nurb(&k)?, second_base.natural_uv_domain_with_nurb(&k)?];
    let hit = edge::curve(&body, side)?.ok_or("missing transition curve")?.evaluate_point(&k, param)?;
    if first.distance(hit) > TOL || eu::face(&body, next_use)? != Some(far) { return Err("crossing left its source edge".into()); }
    let end = if reverse_direction { 0.3 } else { 2.7 };
    let mut values = vec![f64::from(u8::from(opposite)), signed, center.x, center.y, center.z];
    let mut uv = [Point2::new(old_uv.x, old_uv.y), contact.uv_pos(SrfIndex::Second)];
    for i in 0..=4 {
        let x = center.x + (end - center.x) * f64::from(i) / 4.;
        if !FilletSolver::point_on_plane_solve(&mut ops, &k, Some(&mut body), Point3::new(x, 0., 1.),
            Vec3::X, &domains[0], &domains[1], uv[0], uv[1], &mut contact)? {
            return Err(format!("{name}: failed to retrace at {x}").into());
        }
        uv = [contact.uv_pos(SrfIndex::First), contact.uv_pos(SrfIndex::Second)];
        let a = &ops.solver.surface(0)?.ok_or("missing first solved support")?.surface;
        let b = &ops.solver.surface(1)?.ok_or("missing second solved support")?.surface;
        for p in [a.surface.evaluate_point(&k, uv[0])?, a.base_surface().evaluate_point(&k, uv[0])?,
            b.base_surface().evaluate_point(&k, uv[1])?] {
            values.extend([p.x, p.y, p.z]);
        }
    }
    values.extend([f64::from(u8::from(guide_convex)), f64::from(u8::from(side_convex))]);
    print!("{name}");
    for v in values { print!("\t{v:.17e}"); }
    println!();
    Ok(())
}

fn curved_support() -> solidcore::Result<Surface> {
    let mut controls = Vec::new();
    for x in [0., 3.] {
        let y = 0.55 - 0.15 * x;
        controls.extend([Point3::new(x, y, 1.), Point3::new(x + 0.075, y + 0.5, 1.),
            Point3::new(x + 0.15, y + 1., 0.8)]);
    }
    Ok(Surface::from(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 1, v_degree: 2, control_points: &controls, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[2, 2], v_multiplicities: &[3, 3], u_knots: &[0., 3.], v_knots: &[0., 1.],
        knot_type: KnotType::Unspecified, weights: None, uv_domain: None,
    })?))
}

fn split_top(k: &mut Kernel, b: &mut Brep, backward: bool) -> Result<(FaceId, FaceId, EdgeId), Box<dyn Error>> {
    let mut top = None;
    for (id, _) in b.faces().iter() {
        let vertices = face::vertices(b, id, None, false, None)?;
        if !vertices.is_empty() && vertices.iter().all(|&v| b.vertex(v).is_ok_and(|v| v.point.z == 1.)) {
            top = Some(id);
            break;
        }
    }
    let top = top.ok_or("missing top face")?;
    let (y0, y1) = if backward { (0.1, 0.55) } else { (0.55, 0.1) };
    let curve = Curve::from(BSplineCurve::create_line_segment(3, Point3::new(0., y0, 1.), Point3::new(3., y1, 1.))?);
    b.set_editing_enabled(true);
    k.context.set_doing_boolean(true);
    let result = with_kernel_callbacks(k, b, |k, b, env| merge_curves_on_surface(k, b, env,
        &|id, _| notify_ref(EntityRef::Edge(id)), top, TOL, &[curve], None, false));
    k.context.set_doing_boolean(false);
    let (parts, _) = result?;
    let [new] = parts.as_slice() else { return Err("expected a single added support".into()); };
    let guide = edge_at(k, b, Point3::new(1.5, 0., 1.))?;
    let uses = edge::faces(b, guide, None)?;
    let (near, far) = if uses.contains(&top) { (top, *new) } else { (*new, top) };
    Ok((near, far, edge_at(k, b, Point3::new(1.5, 0.5 * (y0 + y1), 1.))?))
}

pub(crate) fn edge_at(k: &Kernel, b: &Brep, point: Point3) -> Result<EdgeId, Box<dyn Error>> {
    for id in b.edges().ids() {
        let curve = edge::curve(b, id)?.ok_or("missing edge curve")?;
        if curve.evaluate_point(k, edge::interval(b, id)?.mid())?.distance(point) < TOL { return Ok(id); }
    }
    Err(format!("missing edge at {point:?}").into())
}

fn on_face(b: &Brep, edge: EdgeId, face: FaceId) -> Result<solidcore::topology::EdgeuseId, Box<dyn Error>> {
    edge::edgeuses(b, edge, None, None)?.into_iter().find(|&id| eu::face(b, id).ok().flatten() == Some(face))
        .ok_or_else(|| "missing occurrence on support".into())
}
