use solidcore::{
    EntityRef, Kernel, Point3,
    blend::{
        fillet_corner::p3::{CornerFilletBrep, CornerPatchEnv, FilletCorner, FilletCornerKind, IndexedSolvers},
        fillet_executive::api::create_face_from_surface,
        fillet_geom::p1::{FilStatus, FilletBrep, FilletEdgeType, FilletVertex, FilletVertexType},
    },
    curve::curve::Curve,
    geom::tol::USE_DEFAULT,
    intersect::point_class::PointClassType,
    math::Point2,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic::Curve as CurveNet, math::{CPoint, NOW}},
    surface::surface::{Surface, SurfaceKind},
    topology::{brep::{p2::ArenaNotifyState, p3::new_brep}, edgeuse::p1::{mate, primary_edgeuse, uv_trim_curve}},
};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    use FilletVertexType::{FilletXFillet, OnVertex, RailXEdgeuse, RailXRail};
    let points = [Point3::new(0.15, 0.2, 1.), Point3::new(0.76, 0.25, 1.), Point3::new(0.25, 0.7, 1.)];
    let symmetric = [Point3::new(0.25, 0.25, 1.), Point3::new(0.75, 0.25, 1.), Point3::new(0.25, 0.75, 1.)];
    for (name, kind, vertices, roles) in [
        ("scalene", FilletCornerKind::ConvexNByN, points, [RailXRail; 3]),
        ("symmetric", FilletCornerKind::ConvexNByN, symmetric, [RailXRail; 3]),
        ("rail-edge", FilletCornerKind::NByTwo, points, [RailXRail, RailXRail, RailXEdgeuse]),
        ("rail-join", FilletCornerKind::NByTwo, points, [FilletXFillet, RailXRail, RailXEdgeuse]),
        ("end-vertex", FilletCornerKind::NByOne, points, [RailXEdgeuse, RailXRail, OnVertex]),
        ("face-supported", FilletCornerKind::NByTwo, points, [RailXRail, RailXRail, RailXEdgeuse]),
    ] {
        observe(name, kind, &vertices, &roles, None)?;
    }
    Ok(())
}

pub(super) fn run_mixed() -> Result<(), Box<dyn std::error::Error>> {
    use FilletVertexType::{OnVertex, RailXRail};
    for (name, points, curved) in [
        ("straight", [Point3::new(0.48, 0.2, 1.), Point3::new(0.82, 0.2, 1.),
            Point3::new(0.35, 0.75, 1.), Point3::new(0.15, 0.2, 1.)], false),
        ("curved", [Point3::new(0.48, 0.18, 1.), Point3::new(0.82, 0.23, 1.),
            Point3::new(0.35, 0.75, 1.), Point3::new(0.15, 0.25, 1.)], true),
    ] {
        observe(name, FilletCornerKind::ThreeByTwoMixed, &points, &[OnVertex, RailXRail, RailXRail, RailXRail], Some(curved))?;
    }
    Ok(())
}

fn observe(name: &str, kind: FilletCornerKind, points: &[Point3], roles: &[FilletVertexType], mixed: Option<bool>)
    -> Result<(), Box<dyn std::error::Error>>
{
    let mut kernel = Kernel::default();
    let mut target = new_brep(&mut kernel, USE_DEFAULT, USE_DEFAULT)?;
    let plane = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::new(0., 0., 1.), Point3::new(1., 0., 1.),
        Point3::new(0., 1., 1.), Point3::new(1., 1., 1.),
    )?);
    let support = create_face_from_surface(&mut kernel, &mut target, &plane)?;
    let mut pseudo = FilletBrep::new();
    let mut corner = FilletCorner::new(kind, None, None, None, 1e-6, 0.007);
    corner.extended_surface_patch = true;
    for (&point, &role) in points.iter().zip(roles) {
        let id = pseudo.brep_mut().add_vertex(point)?;
        let mut record = FilletVertex::new(&kernel, None);
        record.set_fillet_vertex_type(role);
        if name == "face-supported" && role == FilletVertexType::RailXEdgeuse {
            record.set_point_class(PointClassType::Face, Some(EntityRef::Face(support)));
            record.set_original_uv(Point2::new(point.x, point.y));
        }
        pseudo.insert_fillet_vertex(id, record);
        corner.vertices.push(id);
    }
    for i in 0..points.len() {
        let next = (i + 1) % points.len();
        let id = pseudo.make_fillet_edge(Some(corner.vertices[i]), Some(corner.vertices[next]), None)?;
        let record = pseudo.fillet_edge_mut(id)?;
        record.set_original_face(Some(support));
        // The cubic marker sends the native default constructor to its Coons fallback.
        if mixed.is_some() && i == 0 {
            record.set_fillet_edge_type(FilletEdgeType::OnEdge);
        } else if mixed.is_some() && i == 3 {
            record.set_fillet_edge_type(FilletEdgeType::OnExtendEdge);
        } else if i == usize::from(mixed.is_some()) {
            record.set_fillet_edge_type(FilletEdgeType::RailRailInterpolation);
            record.set_status(FilStatus::CubicRailRailInterpolate);
        }
        let (start, end) = (points[i], points[next]);
        let spatial = rim_curve(3, start, end, i, mixed == Some(true))?;
        let edge = pseudo.brep_mut().edge_mut(id)?;
        edge.interval = spatial.natural_interval();
        edge.curve = Some(Curve::from(spatial));
        let primary = primary_edgeuse(pseudo.brep(), id)?.ok_or("missing primary use")?;
        let opposite = mate(pseudo.brep(), primary)?.ok_or("missing mate")?;
        let trace = rim_curve(2, Point3::new(start.x, start.y, 0.), Point3::new(end.x, end.y, 0.), i, mixed == Some(true))?;
        pseudo.set_edgeuse_uv_curve(opposite, Some(Curve::from(trace)), true, false)?;
        corner.edges.push(id);
    }
    let mut body = new_brep(&mut kernel, USE_DEFAULT, USE_DEFAULT)?;
    let mut state = ArenaNotifyState::new(&body);
    let mut output = CornerFilletBrep { brep: &mut body, notify: state.env(None) };
    let extension = if mixed.is_some() { Some(corner.edges[3]) } else { None };
    let mut env = CornerPatchEnv {
        k: &mut kernel, target: &target, pseudo: &mut pseudo, solvers: &IndexedSolvers(&[]),
        fillet: Some(&mut output), note_face_error: &mut |_| {},
    };
    if mixed.is_some() {
        corner.create_corner_patch_3x2_with(&mut env)?;
    } else {
        corner.create_corner_patch_default_with(&mut env)?;
    }
    let [surface] = corner.surfaces.as_slice() else { return Err("expected a single triangular patch".into()) };
    let SurfaceKind::BSpline(patch) = surface.kind() else { return Err("expected the Coons fallback".into()) };
    let domain = patch.natural_uv_domain();
    let (min, max) = (domain.min(), domain.max());
    print!("{name}\t{}\t{}\t{}", body.face_list().len(), body.edge_list().len(), body.vertex_list().len());
    for (u, v) in [(0., 1.), (0.5, 1.), (1., 1.), (0.2, 0.25), (0.6, 0.4), (0.4, 0.8)] {
        let uv = Point2::new(min.x + u * (max.x - min.x), min.y + v * (max.y - min.y));
        let p = patch.evaluate_simple(uv, 0, 0, true, true, false)?[0][0];
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
    }
    if let Some(extension) = extension {
        let spatial = pseudo.brep().edge(extension)?.curve.as_ref().ok_or("missing joined curve")?;
        let primary = primary_edgeuse(pseudo.brep(), extension)?.ok_or("missing joined edge use")?;
        let opposite = mate(pseudo.brep(), primary)?.ok_or("missing joined edge mate")?;
        let trace = uv_trim_curve(pseudo.brep(), opposite)?.0.ok_or("missing joined UV curve")?;
        let range = spatial.natural_interval();
        print!("\t{}\t{}", corner.edges.len(), corner.vertices.len());
        for fraction in [0., 0.2, 0.5, 0.8, 1.] {
            let p = spatial.evaluate_point(&kernel, range.evaluate(fraction))?;
            let uv = trace.evaluate_point(&kernel, trace.natural_interval().evaluate(fraction))?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z, uv.x, uv.y);
        }
    }
    println!();
    Ok(())
}

fn rim_curve(dimension: u64, start: Point3, end: Point3, index: usize, curved: bool)
    -> solidcore::Result<BSplineCurve>
{
    if !curved || (index != 0 && index != 3) {
        return BSplineCurve::create_line_segment(dimension, start, end);
    }
    let middle = if index == 0 { 0.61 } else { 0.36 };
    let points = vec![CPoint::new(start.x, start.y, start.z, NOW), CPoint::new(middle, 0.18, start.z, NOW),
        CPoint::new(end.x, end.y, end.z, NOW)];
    Ok(BSplineCurve::from_nurb(CurveNet::new(points, 2, vec![0., 0., 0., 1., 1., 1.])?, dimension, false))
}
