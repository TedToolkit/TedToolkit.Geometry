use std::error::Error;

use solidcore::{
    Brep, Kernel, Point3, Vec3,
    blend::{
        fillet_geom::{
            p1::{CornerLookup, FilStatus, FilletBrep, FilletEdgeType, FilletEdgeuse, FilletGeomType,
                FilletSolverId, FilletVertex, FilletVertexType, FilletVertexuse},
            p3::new_solver_fillet_geom,
        },
        fillet_solver::p1::FilletSolver,
    },
    curve::curve::{Curve, CurveKind},
    geom::{extent1d::Extent1d, extent2d::Extent2d, vector2d::Vec2},
    nurbs::{
        b_spline_curve::p1::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
        b_spline_surface_n_lib::p2::OrientType,
    },
    surface::{plane::Plane, surface::Surface},
    topology::{Edgeuse, Vertexuse, VertexuseOwner},
};

// A reduced #1260 case that exercises the existing-curve branch of CalcFilletIntFillet.
pub(super) fn run(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let mut fb = FilletBrep::new();
    let first = fb.brep_mut().add_vertex(Point3::new(0.2, 0., 0.))?;
    let last = fb.brep_mut().add_vertex(Point3::new(1., 4e-6, 0.))?;
    for id in [first, last] {
        let mut vertex = FilletVertex::new(k, None);
        vertex.set_fillet_vertex_type(FilletVertexType::FilletXFillet);
        vertex.set_status(FilStatus::Processed);
        fb.insert_fillet_vertex(id, vertex);
    }
    let edge = fb.new_fillet_edge(first, last, None)?;
    fb.fillet_edge_mut(edge)?.set_fillet_edge_type(FilletEdgeType::FilletXFillet);
    let points = [Point3::ZERO, Point3::new(1., 0., 0.), Point3::new(1., 1e-5, 0.), Point3::new(1., 5e-5, 0.)];
    {
        let item = fb.brep_mut().edge_mut(edge)?;
        item.curve = Some(spline(3, &points)?);
        item.interval = Extent1d::from_min_max(0., 3.);
    }

    let mut solvers = [FilletSolver::new(1e-7, 0.01, 0.01), FilletSolver::new(1e-7, 0.01, 0.01)];
    for (i, (vertex, orientation)) in [(first, OrientType::Same), (last, OrientType::Opposite)].into_iter().enumerate() {
        let uk = Extent2d::from_bounds(-1., -1., 4., 4.);
        let support = Surface::from(Plane::new(Point3::ZERO, Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.),
            Vec2::new(1., 1.), &uk));
        let mut geom = new_solver_fillet_geom(k, FilletSolverId(i as u32), &solvers[i], FilletGeomType::Blends)?;
        geom.set_fillet_surface(Some(support));
        let geom = fb.add_geom(geom);
        let body = fb.brep_mut();
        let use_id = body.add_edgeuse_record(Edgeuse::default())?;
        let vertex_use = body.add_vertexuse_record(Vertexuse::default())?;
        let side = body.edgeuse_mut(use_id)?;
        side.edge = Some(edge);
        side.orientation = orientation;
        side.vertexuse = Some(vertex_use);
        side.uv_trim_curve = Some(spline(2, &points)?);
        let record = body.vertexuse_mut(vertex_use)?;
        record.vertex = Some(vertex);
        record.owner = VertexuseOwner::Edgeuse(Some(use_id));
        body.vertex_mut(vertex)?.vertexuses.push(vertex_use);
        body.edge_mut(edge)?.edgeuses.push(use_id);
        fb.insert_fillet_edgeuse(use_id, FilletEdgeuse::default());
        fb.insert_fillet_vertexuse(vertex_use, FilletVertexuse::new());
        fb.set_edgeuse_fillet_geom(use_id, Some(geom))?;
    }

    fb.calc_edge_fillet_int_fillet(k, edge, None, CornerLookup::default(), &mut solvers, &Brep::new())?;
    let output = fb.brep().edge(edge)?.curve.as_ref().ok_or("trimmed section")?;
    let CurveKind::BSpline(output) = output.kind() else { return Err("expected a spline".into()); };
    let data = output.gw_nurb().ok_or("trimmed spline data")?;
    print!("short-tail\t{}", data.cpts().len());
    for knot in data.knots() { print!("\t{knot:.17e}"); }
    for point in data.cpts() { print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z); }
    println!();
    Ok(())
}

fn spline(dim: u64, points: &[Point3]) -> Result<Curve, Box<dyn Error>> {
    let controls: Vec<_> = points.iter().map(|p| Point3::new(p.x, p.y,
        if dim == 2 { solidcore::nurbs::math::NOZ } else { p.z })).collect();
    Ok(Curve::from(BSplineCurve::create_canonical(&CanonicalData {
        dim, degree: 1, control_points: &controls, form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &[2, 1, 1, 2], knots: &[0., 1., 2., 3.],
        knot_type: KnotType::Unspecified, weights: None, trim: None,
    })?))
}
