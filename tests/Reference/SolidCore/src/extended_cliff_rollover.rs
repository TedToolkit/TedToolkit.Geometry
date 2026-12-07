#[allow(dead_code)]
#[path = "cliff_rollover_rail.rs"]
mod rail_reference;

use solidcore::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletEdgeType, FilletGeom, FilletGeomType, FilletSolverId, FilletVertex,
};
use solidcore::blend::fillet_solver::p1::{compute_support_edge, FilletExecutiveRef, FilletSolver, RetainedRailOwnership};
use solidcore::curve::curve::Curve;
use solidcore::error::EntityRef;
use solidcore::geom::attribute::AttributeStore;
use solidcore::mass::integrator::properties::face_area;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, KnotType};
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use solidcore::primitive::api_primitives::create_box;
use solidcore::surface::surface::Surface;
use solidcore::topology::{
    brep_cache::{arena_identity, CacheObject}, edge, edgeuse::p1 as eu, topology::NotifyRecords, EdgeId, VertexId,
};
use solidcore::{Brep, Kernel, Point3};
use std::error::Error;

const TOL: f64 = 1e-6;

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "extended cliff reference worker panicked")??;
    Ok(())
}

fn capture() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    for (key, closed, y, heights, distance) in [
        ("open-forward", false, 0., &[1.25, 1.25][..], 0.5),
        ("open-reverse", false, 2., &[1.25, 1.25][..], 0.5),
        ("closed-plane", true, 0., &[1.25, 1.25][..], 0.5),
        ("closed-reverse", true, 2., &[1.25, 1.25][..], 0.5),
        ("closed-quadratic", true, 0., &[1.12, 1.12, 1.45][..], 0.5),
        ("short-extension", true, 0., &[1.25, 1.25][..], 0.125),
    ] {
        let target = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
        observe(&mut k, &target, key, closed, y, heights, distance)?;
    }
    Ok(())
}

fn observe(k: &mut Kernel, target: &Brep, key: &str, closed: bool, y: f64, heights: &[f64], distance: f64)
    -> Result<(), Box<dyn Error>>
{
    let count = if closed { 4 } else { 3 };
    let degree = heights.len() - 1;
    let controls: Vec<_> = heights.iter().enumerate().flat_map(|(i, z)| {
        let x = 3. * i as f64 / degree as f64;
        [Point3::new(x, 0., *z), Point3::new(x, 2., *z)]
    }).collect();
    let blend = Surface::from(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: degree, v_degree: 1, control_points: &controls, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[degree + 1, degree + 1], v_multiplicities: &[2, 2], u_knots: &[0., 3.], v_knots: &[0., 2.],
        knot_type: KnotType::Unspecified, weights: None, uv_domain: None,
    })?);
    let sid = FilletSolverId(0);
    let mut fb = FilletBrep::new();
    let mut geom = FilletGeom::new(k, None, FilletGeomType::CliffRollover)?;
    geom.solver = Some(sid);
    geom.set_fillet_surface(Some(blend.clone()));
    let rollover = fb.add_geom(geom);

    let mut use_ = rail_reference::start_guide(target, y)?;
    let mut paths = Vec::new();
    let mut joints = Vec::new();
    for i in 0..count {
        let radial = eu::radial(target, use_)?.ok_or("missing adjacent use")?;
        let face = eu::face(target, radial)?.ok_or("missing adjacent face")?;
        let side_edge = eu::edge(target, use_)?.ok_or("missing original side edge")?;
        let position = guide_start(target, use_)?;
        let ready = !closed && i == 0;
        joints.push(joint(k, &mut fb, position, ready.then_some(Point3::new(0., y, heights[0])))?);
        paths.push((face, side_edge));
        use_ = eu::ccw_edgeuse(target, use_)?.ok_or("missing next guide use")?;
    }
    if !closed {
        let position = guide_start(target, use_)?;
        joints.push(joint(k, &mut fb, position, Some(Point3::new(0., 2. - y, heights[0])))?);
    }

    let mut sections = Vec::new();
    let mut side_geoms = Vec::new();
    let mut solver = FilletSolver::new(TOL, 1e-3, TOL);
    solver.executive = Some(FilletExecutiveRef);
    for (i, (face, side_edge)) in paths.iter().copied().enumerate() {
        let next = (i + 1) % joints.len();
        let raw = (i == 0).then(|| rail_reference::raw_rail(y, heights)).transpose()?;
        let rail = make_edge(&mut fb, [joints[i].0, joints[next].0], FilletEdgeType::CliffRail, raw)?;
        let side_geom = solver.create_cliff_roll_over_side_fg(k, target, &mut fb, sid, rail, side_edge, face, false, distance)?
            .ok_or("no side patch from native solver")?;
        // These stages refer directly to the untrimmed supports, without a target trim classifier.
        let support = fb.geom_mut(side_geom)?.fillet_surface_mut(None)?.ok_or("missing side support")?;
        support.set_owner(None);
        sections.push(rail);
        side_geoms.push(side_geom);
    }
    fb.geom_mut(rollover)?.set_rail(0, Some(sections[0]));
    fb.geom_mut(rollover)?.other_rails1.extend_from_slice(&sections[1..]);
    let regular_start = vertex(k, &mut fb, Point3::new(0., 2. - y, heights[0]), true)?;
    let regular_end = vertex(k, &mut fb, Point3::new(3., 2. - y, heights[degree]), true)?;
    let regular = make_edge(&mut fb, [regular_start, regular_end], FilletEdgeType::Rail,
        Some(rail_reference::raw_rail(2. - y, heights)?))?;
    fb.geom_mut(rollover)?.set_rail(1, Some(regular));

    let mut attributes = AttributeStore::default();
    let first = usize::from(!closed);
    for &(_, edge) in &joints[first..count] {
        let computed = RetainedRailOwnership::with_context(k, &mut fb, &mut attributes, |k, fb, owner|
            compute_support_edge(k, fb, owner, edge, rollover, TOL, 1e-3));
        if let Err(error) = computed {
            if key == "short-extension" && !error.is_unported() {
                row(key, &[0.]);
                return Ok(());
            }
            return Err(format!("{key}: {error:?}").into());
        }
    }
    let solvers = [solver];
    fb.trim_cliff_rails(k, rollover, &solvers, target).map_err(|error| format!("{key}: {error:?}"))?;
    let mut values = vec![1., count as f64, joints.len() as f64];
    for &(_, id) in &joints {
        sample(k, &fb, id, &mut values)?;
    }
    for (id, geom) in sections.into_iter().zip(side_geoms) {
        sample(k, &fb, id, &mut values)?;
        let original = fb.geom(geom)?.rail(1).ok_or("missing original-edge rail")?;
        sample(k, &fb, original, &mut values)?;
        let mut sheet = Brep::new_with_infinite_region()?;
        let key_of = |entity| match entity {
            EntityRef::Face(id) => arena_identity(CacheObject::Face(id)),
            EntityRef::Edge(id) => arena_identity(CacheObject::Edge(id)),
            EntityRef::Vertex(id) => arena_identity(CacheObject::Vertex(id)),
            _ => arena_identity(CacheObject::Brep),
        };
        let mut env = edge::NotifyEnv {
            records: &mut NotifyRecords::new(), attributes: &mut attributes, context: None, key_of: &key_of,
        };
        fb.make_face_brep(k, geom, &solvers, &mut sheet, &mut env)
            .map_err(|error| format!("{key} side face: {error:?}"))?;
        let face = sheet.faces().iter().next().ok_or("native side patch is empty")?.0;
        values.push(face_area(k, &mut sheet, face, 1e-8)?);
    }
    row(key, &values);
    Ok(())
}

fn guide_start(b: &Brep, use_: solidcore::topology::EdgeuseId) -> Result<Point3, Box<dyn Error>> {
    let vu = eu::vertexuse(b, use_)?.ok_or("missing source vertex use")?;
    Ok(b.vertex(b.vertexuse(vu)?.vertex.ok_or("missing source vertex")?)?.point)
}

fn joint(k: &Kernel, fb: &mut FilletBrep, foot: Point3, ready: Option<Point3>) -> solidcore::Result<(VertexId, EdgeId)> {
    let a = vertex(k, fb, foot, true)?;
    let b = vertex(k, fb, ready.unwrap_or(foot), ready.is_some())?;
    let curve = ready.map(|end| BSplineCurve::create_line_segment(3, foot, end).map(Curve::from)).transpose()?;
    let edge = make_edge(fb, [a, b], FilletEdgeType::OnExtendEdge, curve)?;
    Ok((b, edge))
}

pub(crate) fn vertex(k: &Kernel, fb: &mut FilletBrep, p: Point3, ready: bool) -> solidcore::Result<VertexId> {
    let id = fb.brep_mut().add_vertex(p)?;
    let mut data = FilletVertex::new(k, None);
    if ready { data.set_status(FilStatus::Processed); }
    fb.insert_fillet_vertex(id, data);
    Ok(id)
}

pub(crate) fn make_edge(fb: &mut FilletBrep, ends: [VertexId; 2], kind: FilletEdgeType, curve: Option<Curve>) -> solidcore::Result<EdgeId> {
    let id = fb.make_fillet_edge(Some(ends[0]), Some(ends[1]), None)?;
    fb.fillet_edge_mut(id)?.set_fillet_edge_type(kind);
    if let Some(curve) = curve {
        let e = fb.brep_mut().edge_mut(id)?;
        e.interval = curve.natural_interval();
        e.curve = Some(curve);
    }
    Ok(id)
}

pub(crate) fn sample(k: &Kernel, fb: &FilletBrep, id: EdgeId, values: &mut Vec<f64>) -> Result<(), Box<dyn Error>> {
    let curve = edge::curve(fb.brep(), id)?.ok_or("missing section or rail")?;
    let range = curve.natural_interval();
    for i in 0..=4 {
        let p = curve.evaluate_point(k, range.evaluate(f64::from(i) / 4.))?;
        values.extend([p.x, p.y, p.z]);
    }
    Ok(())
}

pub(crate) fn row(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
