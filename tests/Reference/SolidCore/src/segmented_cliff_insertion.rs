#[allow(dead_code)]
#[path = "cliff_rollover_rail.rs"]
mod rails;
#[allow(dead_code)]
#[path = "extended_cliff_rollover.rs"]
mod topology;

use solidcore::{
    Brep, EdgeId, Kernel, Point3,
    blend::{
        fillet_geom::p1::{FilletBrep, FilletEdgeType, FilletGeom, FilletGeomType, FilletSolverId, FilletVertexType},
        fillet_solver::p1::{FilletExecutiveRef, FilletSolver},
    },
    error::EntityRef,
    intersect::point_class::PointClassType,
    mass::integrator::properties::{brep_area, brep_volume_default, face_area},
    nurbs::{
        b_spline_curve::KnotType,
        b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData},
        b_spline_surface_n_lib::p2::OrientType,
    },
    primitive::api_primitives::create_box,
    surface::surface::Surface,
    topology::{
        brep::{
            p3::{edit_brep, with_kernel_callbacks}, p4::stitch_faces, p5::remove_faces_notified,
            p7::{make_face_with_curves, FaceCurvesInput}, p10::merge_curves_on_surface,
        },
        edge, edgeuse::p1 as eu, face::p4 as face_query, loopuse::notify_ref,
    },
};
use std::error::Error;

const TOL: f64 = 1e-6;
const CORNER: Point3 = Point3::new(3., 0., 1.);

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| run().map_err(|error| error.to_string()))?
        .join().map_err(|_| "segmented cliff insertion worker panicked")??;
    Ok(())
}

fn run() -> Result<(), Box<dyn Error>> {
    for (name, heights) in [
        ("plane", &[1.8, 0.6][..]),
        ("quadratic", &[2.25, 1.2, 0.55][..]),
        ("outside", &[2.45, 1.25][..]),
    ] {
        observe(name, heights)?;
    }
    Ok(())
}

fn observe(name: &str, heights: &[f64]) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let mut target = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
    let corner = target.vertices().iter().find(|(_, v)| v.point == CORNER)
        .map(|(id, _)| id).ok_or("missing target corner")?;
    let edges = [
        edge_at(&k, &target, Point3::new(1.5, 0., 1.))?,
        edge_at(&k, &target, Point3::new(3., 0., 0.5))?,
        edge_at(&k, &target, Point3::new(3., 1., 1.))?,
    ];
    let mut sides = Vec::new();
    for i in 0..edges.len() {
        let faces = edge::faces(&target, edges[i], None)?;
        let next = edge::faces(&target, edges[(i + 1) % edges.len()], None)?;
        sides.push(*faces.iter().find(|face| next.contains(face)).ok_or("no shared side support")?);
    }

    let degree = heights.len() - 1;
    let controls: Vec<_> = heights.iter().enumerate().flat_map(|(i, z)| {
        let x = 3. * i as f64 / degree as f64;
        [Point3::new(x, 0., *z), Point3::new(x, 2., *z + 1.)]
    }).collect();
    let blend = Surface::from(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: degree, v_degree: 1, control_points: &controls, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[degree + 1, degree + 1], v_multiplicities: &[2, 2],
        u_knots: &[0., 3.], v_knots: &[0., 2.], knot_type: KnotType::Unspecified, weights: None, uv_domain: None,
    })?);
    let mut fb = FilletBrep::new();
    let sid = FilletSolverId(0);
    let mut definition = FilletGeom::new(&k, None, FilletGeomType::CliffRollover)?;
    definition.solver = Some(sid);
    definition.set_fillet_surface(Some(blend.clone()));
    let geom = fb.add_geom(definition);
    let mut solver = FilletSolver::new(TOL, 1e-3, TOL);
    solver.executive = Some(FilletExecutiveRef);
    let mut contacts = Vec::new();
    for edge in edges {
        let vertex = topology::vertex(&k, &mut fb, Point3::ZERO, false)?;
        let record = fb.fillet_vertex_mut(vertex)?;
        record.set_fillet_vertex_type(FilletVertexType::CliffRailXEdge);
        let primary = eu::primary_edgeuse(&target, edge)?.ok_or("missing original edge use")?;
        record.set_point_class(PointClassType::Edgeuse, Some(EntityRef::Edgeuse(primary)));
        contacts.push(vertex);
    }
    let mut cliff = Vec::new();
    for (i, &face) in sides.iter().enumerate() {
        let raw = (i == 0).then(|| rails::raw_rail(0., heights)).transpose()?;
        let id = topology::make_edge(&mut fb, [contacts[i], contacts[(i + 1) % contacts.len()]],
            FilletEdgeType::CliffRail, raw)?;
        if solver.create_cliff_roll_over_side_fg(&k, &target, &mut fb, sid, id, edges[i], face, true, 0.)?.is_some() {
            return Err("trimming unexpectedly extended the support".into());
        }
        let mut surface = target.face(face)?.surface.as_ref().ok_or("missing side support")?.clone_for_evaluation()?;
        surface.set_owner(None);
        let mut side = FilletGeom::new(&k, None, FilletGeomType::Default)?;
        side.set_fillet_surface(Some(surface));
        let side = fb.add_geom(side);
        let primary = eu::primary_edgeuse(fb.brep(), id)?.ok_or("missing cliff rail use")?;
        fb.set_edgeuse_fillet_geom(primary, Some(side))?;
        cliff.push(id);
    }
    fb.geom_mut(geom)?.set_rail(0, Some(cliff[0]));
    fb.geom_mut(geom)?.other_rails1.extend_from_slice(&cliff[1..]);
    let start = topology::vertex(&k, &mut fb, Point3::new(0., 2., heights[0] + 1.), true)?;
    let end = topology::vertex(&k, &mut fb, Point3::new(3., 2., heights[degree] + 1.), true)?;
    let raised: Vec<_> = heights.iter().map(|z| z + 1.).collect();
    let ordinary = topology::make_edge(&mut fb, [start, end], FilletEdgeType::Rail, Some(rails::raw_rail(2., &raised)?))?;
    fb.geom_mut(geom)?.set_rail(1, Some(ordinary));
    let result = fb.trim_cliff_rails(&k, geom, &[solver], &target);
    if name == "outside" {
        if result.as_ref().is_err_and(|err| !err.is_unported()) && !fb.fillet_vertex(contacts[0])?.is_processed() {
            topology::row(name, &[0.]);
            return Ok(());
        }
        return Err(format!("native outside case did not refuse its first contact: {result:?}").into());
    }
    result.map_err(|error| format!("{name} rail trace: {error:?}"))?;

    let mut discard = Vec::new();
    let mut spatial = Vec::new();
    let mut trims = Vec::new();
    let mut trimmed_areas = Vec::new();
    for (rail, face) in cliff.into_iter().zip(sides) {
        let curve = edge::curve(fb.brep(), rail)?.ok_or("missing trimmed rail")?.clone();
        let primary = eu::primary_edgeuse(fb.brep(), rail)?.ok_or("missing trimmed rail use")?;
        let uv = fb.brep().edgeuse(primary)?.uv_trim_curve.as_ref().ok_or("missing blend trim")?.clone();
        target.set_editing_enabled(true);
        k.context.set_doing_boolean(true);
        let cut = with_kernel_callbacks(&mut k, &mut target, |k, b, env| merge_curves_on_surface(
            k, b, env, &|id, _| notify_ref(EntityRef::Edge(id)), face, TOL, std::slice::from_ref(&curve), None, false,
        ));
        k.context.set_doing_boolean(false);
        let (parts, _) = cut.map_err(|error| format!("{name} face trim: {error:?}"))?;
        let [other] = parts.as_slice() else { return Err("expected two fragments after each rail trim".into()); };
        let has_corner = |id| face_query::vertices(&target, id, None, false, None).map(|vv| vv.contains(&corner));
        let a = has_corner(face)?;
        let b = has_corner(*other)?;
        if a == b { return Err("ambiguous removed fragment".into()); }
        discard.push(if a { face } else { *other });
        trimmed_areas.push(face_area(&k, &mut target, if a { *other } else { face }, 1e-8)?);
        spatial.push(Some(curve));
        trims.push(uv);
    }
    edit_brep(&mut k, &mut target, |k, b, scope| remove_faces_notified(k, b, b.editing_enabled(), &discard, scope.env))?;
    let domain = blend.natural_uv_domain_with_nurb(&k)?;
    let region = target.infinite_region();
    let input = FaceCurvesInput {
        loops: vec![spatial.len()], uv_curves: Some(trims), orientations: vec![OrientType::Same; spatial.len()],
        curves_3d: Some(spatial), loop_points: Vec::new(),
    };
    with_kernel_callbacks(&mut k, &mut target, |k, b, env| {
        let key_of = env.key_of;
        make_face_with_curves(k, b, region, input, blend, &domain, OrientType::Same, Some(true),
            &|id| key_of(EntityRef::Face(id)), env)
    }).map_err(|error| format!("{name} blend patch: {error:?}"))?;
    let stitch = stitch_faces(&mut k, &mut target, TOL, None, false)?;
    target.refresh_cached_topology();
    let mut values = vec![
        1., target.face_list().len() as f64, target.edge_list().len() as f64, target.vertex_list().len() as f64,
        stitch.lamina_edges as f64, brep_area(&k, &mut target, 1e-8)?, brep_volume_default(&k, &mut target, 1e-8)?,
    ];
    trimmed_areas.sort_by(f64::total_cmp);
    values.extend(trimmed_areas);
    for vertex in contacts {
        let p = fb.brep().vertex(vertex)?.point;
        values.extend([p.x, p.y, p.z]);
    }
    topology::row(name, &values);
    Ok(())
}

fn edge_at(k: &Kernel, body: &Brep, point: Point3) -> Result<EdgeId, Box<dyn Error>> {
    for id in body.edges().ids() {
        let curve = edge::curve(body, id)?.ok_or("missing original curve")?;
        if curve.evaluate_point(k, edge::interval(body, id)?.mid())?.distance(point) < TOL {
            return Ok(id);
        }
    }
    Err(format!("missing original edge at {point:?}").into())
}
