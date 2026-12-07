use solidcore::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletEdgeType, FilletGeom, FilletGeomType, FilletSolverId, FilletVertex,
    FilletVertexType,
};
use solidcore::blend::fillet_solver::p1::FilletSolver;
use solidcore::curve::curve::Curve;
use solidcore::error::EntityRef;
use solidcore::intersect::point_class::PointClassType;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use solidcore::primitive::api_primitives::create_box;
use solidcore::surface::surface::Surface;
use solidcore::topology::{edge, edgeuse::p1 as eu, face::p4 as face, EdgeId, EdgeuseId, FaceId, VertexId};
use solidcore::{Brep, Kernel, Point3};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "cliff rail reference worker panicked")??;
    Ok(())
}

fn capture() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let target = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
    for (key, reverse, heights) in [
        ("forward", false, &[0.5, 0.5][..]),
        ("reverse", true, &[0.5, 0.5][..]),
        ("curved", false, &[0.35, 0.35, 0.89][..]),
        ("missing-crossing", false, &[1.3, 1.3][..]),
    ] {
        observe(&k, &target, key, reverse, heights)?;
    }
    Ok(())
}

fn observe(k: &Kernel, target: &Brep, key: &str, reverse: bool, heights: &[f64]) -> Result<(), Box<dyn Error>> {
    let y = if reverse { 2. } else { 0. };
    let (side_faces, crossings) = guide_run(target, y)?;
    let points: Vec<_> = heights.iter().enumerate().flat_map(|(i, z)| {
        let x = 3. * i as f64 / (heights.len() - 1) as f64;
        [Point3::new(x, 0., *z), Point3::new(x, 2., *z)]
    }).collect();
    let degree = heights.len() - 1;
    let surface = Surface::from(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: degree, v_degree: 1, control_points: &points, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[degree + 1, degree + 1], v_multiplicities: &[2, 2],
        u_knots: &[0., 3.], v_knots: &[0., 2.], knot_type: KnotType::Unspecified, weights: None, uv_domain: None,
    })?);

    let mut b = FilletBrep::new();
    let sid = FilletSolverId(0);
    let mut definition = FilletGeom::new(k, None, FilletGeomType::CliffRollover)?;
    definition.solver = Some(sid);
    definition.set_fillet_surface(Some(surface));
    let geom = b.add_geom(definition);

    let start = Point3::new(0., y, heights[0]);
    let end = Point3::new(0., 2. - y, heights[0]);
    let v = [
        make_vertex(k, &mut b, start, None)?,
        make_vertex(k, &mut b, Point3::ZERO, Some(crossings[0]))?,
        make_vertex(k, &mut b, Point3::ZERO, Some(crossings[1]))?,
        make_vertex(k, &mut b, end, None)?,
    ];
    let mut rails = Vec::new();
    for i in 0..side_faces.len() {
        let initial = (i == 0).then(|| raw_rail(y, heights)).transpose()?;
        let id = make_edge(&mut b, [v[i], v[i + 1]], FilletEdgeType::CliffRail, initial)?;
        let mut support = target.face(side_faces[i])?.surface.as_ref()
            .ok_or("side face has no surface")?.clone_for_evaluation()?;
        support.set_owner(None);
        let mut side = FilletGeom::new(k, None, FilletGeomType::Default)?;
        side.set_fillet_surface(Some(support));
        let side_geom = b.add_geom(side);
        let primary = eu::primary_edgeuse(b.brep(), id)?.ok_or("missing primary rail use")?;
        b.set_edgeuse_fillet_geom(primary, Some(side_geom))?;
        rails.push(id);
    }
    b.geom_mut(geom)?.set_rail(0, Some(rails[0]));
    b.geom_mut(geom)?.other_rails1.extend_from_slice(&rails[1..]);

    let ordinary_end = make_vertex(k, &mut b, Point3::new(3., 2. - y, heights[degree]), None)?;
    let ordinary = make_edge(&mut b, [v[3], ordinary_end], FilletEdgeType::Rail, Some(raw_rail(2. - y, heights)?))?;
    b.geom_mut(geom)?.set_rail(1, Some(ordinary));
    if let Err(error) = b.trim_cliff_rails(k, geom, &[FilletSolver::new(1e-6, 1e-3, 1e-6)], target) {
        if key == "missing-crossing" &&
            !b.fillet_vertex(v[1])?.is_processed() &&
            !b.fillet_vertex(v[2])?.is_processed() {
            row(key, &[0.]);
            return Ok(());
        }
        return Err(format!("{key}: {error:?}").into());
    }
    let mut samples = vec![1., rails.len() as f64];
    for id in &v[1..3] {
        let p = b.brep().vertex(*id)?.point;
        samples.extend([f64::from(u8::from(b.fillet_vertex(*id)?.is_processed())), p.x, p.y, p.z]);
    }
    for id in rails {
        let curve = edge::curve(b.brep(), id)?.ok_or("missing trimmed cliff rail")?;
        let range = curve.natural_interval();
        for i in 0..=8 {
            let p = curve.evaluate_point(k, range.evaluate(f64::from(i) / 8.))?;
            samples.extend([p.x, p.y, p.z]);
        }
    }
    row(key, &samples);
    Ok(())
}

fn guide_run(b: &Brep, y: f64) -> Result<([FaceId; 3], [EdgeuseId; 2]), Box<dyn Error>> {
    let mut guide = start_guide(b, y)?;
    let mut sides = Vec::new();
    let mut crossings = Vec::new();
    for i in 0..3 {
        let radial = eu::radial(b, guide)?.ok_or("missing radial guide use")?;
        sides.push(eu::face(b, radial)?.ok_or("missing adjacent side face")?);
        if i < 2 {
            crossings.push(eu::cw_edgeuse(b, radial)?.ok_or("missing crossing use")?);
            guide = eu::ccw_edgeuse(b, guide)?.ok_or("missing next guide use")?;
        }
    }
    Ok((sides.try_into().unwrap(), crossings.try_into().unwrap()))
}

pub(crate) fn start_guide(b: &Brep, y: f64) -> Result<EdgeuseId, Box<dyn Error>> {
    let mut first = None;
    for (f, _) in b.faces().iter() {
        let points = face::vertices(b, f, None, false, None)?.into_iter()
            .map(|id| b.vertex(id).map(|v| v.point))
            .collect::<solidcore::Result<Vec<_>>>()?;
        if points.is_empty() || !points.iter().all(|p| p.z == 1.) { continue; }
        for (u, item) in b.edgeuses().iter() {
            if eu::face(b, u)? != Some(f) { continue; }
            let Some(id) = item.edge else { continue; };
            let ends = edge::vertices(b, id, None)?.into_iter().flatten()
                .map(|v| b.vertex(v).map(|v| v.point)).collect::<solidcore::Result<Vec<_>>>()?;
            if ends.len() != 2 || !ends.iter().all(|p| p.y == y) { continue; }
            let vu = eu::vertexuse(b, u)?.ok_or("missing guide vertex use")?;
            let v = b.vertexuse(vu)?.vertex.ok_or("missing guide vertex")?;
            first = if b.vertex(v)?.point.x == 0. { Some(u) } else { eu::mate(b, u)? };
            break;
        }
    }
    Ok(first.ok_or("missing initial directed guide use")?)
}

fn make_vertex(k: &Kernel, b: &mut FilletBrep, point: Point3, crossing: Option<EdgeuseId>) -> solidcore::Result<VertexId> {
    let id = b.brep_mut().add_vertex(point)?;
    let mut v = FilletVertex::new(k, None);
    if let Some(use_) = crossing {
        v.set_fillet_vertex_type(FilletVertexType::CliffRailXEdge);
        v.set_point_class(PointClassType::Edgeuse, Some(EntityRef::Edgeuse(use_)));
    } else {
        v.set_status(FilStatus::Processed);
    }
    b.insert_fillet_vertex(id, v);
    Ok(id)
}

fn make_edge(b: &mut FilletBrep, ends: [VertexId; 2], kind: FilletEdgeType, curve: Option<Curve>) -> solidcore::Result<EdgeId> {
    let id = b.make_fillet_edge(Some(ends[0]), Some(ends[1]), None)?;
    b.fillet_edge_mut(id)?.set_fillet_edge_type(kind);
    if let Some(curve) = curve {
        let data = b.brep_mut().edge_mut(id)?;
        data.interval = curve.natural_interval();
        data.tolerance = 1e-6;
        data.curve = Some(curve);
    }
    Ok(id)
}

pub(crate) fn raw_rail(y: f64, heights: &[f64]) -> solidcore::Result<Curve> {
    let degree = heights.len() - 1;
    let points: Vec<_> = heights.iter().enumerate()
        .map(|(i, z)| Point3::new(3. * i as f64 / degree as f64, y, *z)).collect();
    Ok(Curve::from(BSplineCurve::create_canonical(&CanonicalData {
        dim: 3, degree, control_points: &points, form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &[degree + 1, degree + 1], knots: &[0., 3.], knot_type: KnotType::Unspecified,
        weights: None, trim: None,
    })?))
}

fn row(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
