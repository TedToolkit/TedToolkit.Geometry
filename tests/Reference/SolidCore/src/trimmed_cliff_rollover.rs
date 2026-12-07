#[allow(dead_code)]
#[path = "cliff_rollover_rail.rs"]
mod rails;
#[allow(dead_code)]
#[path = "extended_cliff_rollover.rs"]
mod topology;

use solidcore::blend::fillet_geom::p1::{FilletBrep, FilletEdgeType, FilletGeom, FilletGeomType, FilletSolverId, FilletVertexType};
use solidcore::blend::fillet_solver::p1::{FilletExecutiveRef, FilletSolver};
use solidcore::error::EntityRef;
use solidcore::intersect::point_class::PointClassType;
use solidcore::mass::integrator::properties::{brep_area, brep_volume_default, face_area};
use solidcore::nurbs::b_spline_curve::KnotType;
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::primitive::api_primitives::create_box;
use solidcore::surface::surface::Surface;
use solidcore::topology::{
    brep::{
        p3::{edit_brep, with_kernel_callbacks}, p4::stitch_faces, p5::remove_faces_notified,
        p7::{make_face_with_curves, FaceCurvesInput}, p10::merge_curves_on_surface,
    },
    edge, edgeuse::p1 as eu, face::p4 as face_query, loopuse::notify_ref, Brep,
};
use solidcore::{Kernel, Point3};
use std::error::Error;

const TOL: f64 = 1e-6;

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "trimmed cliff reference worker panicked")??;
    Ok(())
}

fn capture() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    for (key, y, heights) in [
        ("plane", 0., &[0.75, 0.75][..]), ("reverse", 2., &[0.75, 0.75][..]),
        ("quadratic", 0., &[0.4, 0.4, 0.85][..]), ("above-corners", 0., &[1.3, 1.3][..]),
    ] {
        let body = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
        observe(&mut k, body, key, y, heights)?;
    }
    Ok(())
}

fn observe(k: &mut Kernel, mut target: Brep, key: &str, y: f64, heights: &[f64]) -> Result<(), Box<dyn Error>> {
    let degree = heights.len() - 1;
    let controls: Vec<_> = heights.iter().enumerate().flat_map(|(i, z)| {
        let x = 3. * i as f64 / degree as f64;
        [Point3::new(x, 0., *z), Point3::new(x, 2., *z)]
    }).collect();
    let blend = Surface::from(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: degree, v_degree: 1, control_points: &controls, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[degree + 1, degree + 1], v_multiplicities: &[2, 2],
        u_knots: &[0., 3.], v_knots: &[0., 2.], knot_type: KnotType::Unspecified, weights: None, uv_domain: None,
    })?);
    let mut directed = rails::start_guide(&target, y)?;
    let guide_face = eu::face(&target, directed)?.ok_or("missing guide face")?;
    let mut sides = Vec::new();
    let mut crossings = Vec::new();
    for _ in 0..4 {
        let radial = eu::radial(&target, directed)?.ok_or("missing side use")?;
        sides.push((eu::face(&target, radial)?.ok_or("missing side face")?, eu::edge(&target, directed)?.ok_or("missing guide edge")?));
        crossings.push(eu::cw_edgeuse(&target, radial)?.ok_or("missing corner edge use")?);
        directed = eu::ccw_edgeuse(&target, directed)?.ok_or("missing next guide use")?;
    }

    let mut fb = FilletBrep::new();
    let sid = FilletSolverId(0);
    let mut g = FilletGeom::new(k, None, FilletGeomType::CliffRollover)?;
    g.solver = Some(sid);
    g.set_fillet_surface(Some(blend.clone()));
    let geom = fb.add_geom(g);
    let mut solver = FilletSolver::new(TOL, 1e-3, TOL);
    solver.executive = Some(FilletExecutiveRef);
    let mut vertices = Vec::new();
    for i in 0..sides.len() {
        let v = topology::vertex(k, &mut fb, Point3::ZERO, false)?;
        let record = fb.fillet_vertex_mut(v)?;
        record.set_fillet_vertex_type(FilletVertexType::CliffRailXEdge);
        record.set_point_class(PointClassType::Edgeuse, Some(EntityRef::Edgeuse(crossings[(i + sides.len() - 1) % sides.len()])));
        vertices.push(v);
    }

    let mut cliff = Vec::new();
    for (i, &(face, original)) in sides.iter().enumerate() {
        let raw = (i == 0).then(|| rails::raw_rail(y, heights)).transpose()?;
        let rail = topology::make_edge(&mut fb, [vertices[i], vertices[(i + 1) % vertices.len()]], FilletEdgeType::CliffRail, raw)?;
        let side = solver.create_cliff_roll_over_side_fg(k, &target, &mut fb, sid, rail, original, face, true, 0.)?;
        if side.is_some() { return Err("native trim branch unexpectedly added a side patch".into()); }
        let mut detached = target.face(face)?.surface.as_ref().ok_or("missing side support")?.clone_for_evaluation()?;
        detached.set_owner(None);
        let mut support = FilletGeom::new(k, None, FilletGeomType::Default)?;
        support.set_fillet_surface(Some(detached));
        let support = fb.add_geom(support);
        let primary = eu::primary_edgeuse(fb.brep(), rail)?.ok_or("missing cliff rail use")?;
        fb.set_edgeuse_fillet_geom(primary, Some(support))?;
        cliff.push(rail);
    }
    fb.geom_mut(geom)?.set_rail(0, Some(cliff[0]));
    fb.geom_mut(geom)?.other_rails1.extend_from_slice(&cliff[1..]);
    let a = topology::vertex(k, &mut fb, Point3::new(0., 2. - y, heights[0]), true)?;
    let b = topology::vertex(k, &mut fb, Point3::new(3., 2. - y, heights[degree]), true)?;
    let ordinary = topology::make_edge(&mut fb, [a, b], FilletEdgeType::Rail, Some(rails::raw_rail(2. - y, heights)?))?;
    fb.geom_mut(geom)?.set_rail(1, Some(ordinary));
    if let Err(error) = fb.trim_cliff_rails(k, geom, &[solver], &target) {
        if key == "above-corners" && !error.is_unported() && !fb.fillet_vertex(vertices[0])?.is_processed() {
            topology::row(key, &[0.]);
            return Ok(());
        }
        return Err(format!("{key} cliff trim: {error:?}").into());
    }

    let mut values = vec![1., sides.len() as f64];
    let mut discard = vec![guide_face];
    let mut spatial = Vec::new();
    let mut trims = Vec::new();
    for (rail, (face, old_edge)) in cliff.into_iter().zip(sides) {
        topology::sample(k, &fb, rail, &mut values)?;
        let curve = edge::curve(fb.brep(), rail)?.ok_or("missing trimmed curve")?.clone();
        let primary = eu::primary_edgeuse(fb.brep(), rail)?.ok_or("missing trimmed use")?;
        let uv = fb.brep().edgeuse(primary)?.uv_trim_curve.as_ref().ok_or("missing blend trim")?.clone();
        let saved = k.context.doing_boolean();
        k.context.set_doing_boolean(true);
        target.set_editing_enabled(true);
        let cut = with_kernel_callbacks(k, &mut target, |k, b, env| merge_curves_on_surface(k, b, env,
            &|id, _| notify_ref(EntityRef::Edge(id)), face, TOL, std::slice::from_ref(&curve), None, false));
        k.context.set_doing_boolean(saved);
        let (parts, _) = cut.map_err(|error| format!("{key} side split: {error:?}"))?;
        let [other] = parts.as_slice() else { return Err(format!("{key}: expected one split-off side").into()); };
        let owns_guide = |id| face_query::edges(&target, id, None, false, None).map(|edges| edges.contains(&old_edge));
        let deleted = if owns_guide(face)? { face } else { *other };
        let kept = if deleted == face { *other } else { face };
        if !owns_guide(deleted)? || owns_guide(kept)? { return Err("ambiguous side split".into()); }
        discard.push(deleted);
        values.push(face_area(k, &mut target, kept, 1e-8)?);
        spatial.push(Some(curve));
        trims.push(uv);
    }
    edit_brep(k, &mut target, |k, b, scope| remove_faces_notified(k, b, b.editing_enabled(), &discard, scope.env))?;
    let reverse = y != 0.;
    if reverse {
        spatial.reverse();
        trims.reverse();
    }
    let domain = blend.natural_uv_domain_with_nurb(k)?;
    let region = target.infinite_region();
    let input = FaceCurvesInput {
        loops: vec![spatial.len()], uv_curves: Some(trims),
        orientations: vec![if reverse { OrientType::Opposite } else { OrientType::Same }; spatial.len()],
        curves_3d: Some(spatial), loop_points: Vec::new(),
    };
    with_kernel_callbacks(k, &mut target, |k, b, env| {
        let key_of = env.key_of;
        make_face_with_curves(k, b, region, input, blend, &domain, OrientType::Same, Some(true),
            &|id| key_of(EntityRef::Face(id)), env)
    }).map_err(|error| format!("{key} cap: {error:?}"))?;
    let stitch = stitch_faces(k, &mut target, TOL, None, false)?;
    target.refresh_cached_topology();
    values.extend([
        target.face_list().len() as f64, target.edge_list().len() as f64, target.vertex_list().len() as f64,
        stitch.lamina_edges as f64, brep_area(k, &mut target, 1e-8)?, brep_volume_default(k, &mut target, 1e-8)?,
    ]);
    topology::row(key, &values);
    Ok(())
}
