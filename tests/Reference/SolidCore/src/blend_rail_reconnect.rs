use solidcore::blend::fillet_geom::p1::{FilStatus, FilletBrep, FilletGeom, FilletGeomType, FilletSolverId, FilletVertex};
use solidcore::blend::fillet_solver::p1::FilletSolver;
use solidcore::curve::curve::Curve;
use solidcore::geom::extent1d::Extent1d;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use solidcore::surface::surface::Surface;
use solidcore::topology::{edge, EdgeId, VertexId};
use solidcore::{Brep, Kernel, Point3};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    for (key, at_start, form, distance) in [
        ("start-line", true, "line", 0.0004), ("end-line", false, "line", 0.0004),
        ("start-rational", true, "rational", 0.0004), ("end-rational", false, "rational", 0.0004),
        ("no-snap", true, "line", 0.02),
        ("end-polyline", false, "polyline", 0.0004), ("end-corner", false, "corner", 0.0004),
    ] {
        capture(&k, key, at_start, form, distance)?;
    }
    Ok(())
}

fn capture(k: &Kernel, key: &str, at_start: bool, form: &str, distance: f64) -> Result<(), Box<dyn Error>> {
    let mut b = FilletBrep::new();
    let mut definition = FilletGeom::new(k, None, FilletGeomType::Default)?;
    let solver_id = FilletSolverId(0);
    definition.solver = Some(solver_id);
    definition.set_fillet_surface(Some(Surface::from(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 1, v_degree: 1,
        control_points: &[p(0., 0.), p(0., 1.), p(2., 0.), p(2., 1.)],
        form: BSplineSurfaceForm::Unspecified, u_multiplicities: &[2, 2], v_multiplicities: &[2, 2],
        u_knots: &[0., 2.], v_knots: &[0., 1.], knot_type: KnotType::Unspecified, weights: None, uv_domain: None,
    })?)));
    let geom = b.add_geom(definition);
    let u = if at_start { distance } else { 2. - distance };
    let first = [make_vertex(k, &mut b, p(0., 0.))?, make_vertex(k, &mut b, p(2., 0.))?];
    let second = [make_vertex(k, &mut b, p(0., 1.))?, make_vertex(k, &mut b, p(2., 1.))?];
    let path = make_edge(&mut b, first, spline(3, 1, &[p(0., 0.), p(u, 0.), p(2., 0.)],
        &[0., u, 2.], &[2, 1, 2], None)?)?;
    let other = make_edge(&mut b, second, spline(3, 1, &[p(0., 1.), p(2., 1.)], &[0., 2.], &[2, 2], None)?)?;
    b.geom_mut(geom)?.set_rail(0, Some(path));
    b.geom_mut(geom)?.set_rail(1, Some(other));

    let x = if at_start { 0. } else { 2. };
    let index = usize::from(!at_start);
    let ends = if at_start { [second[index], first[index]] } else { [first[index], second[index]] };
    let section = make_edge(&mut b, ends, spline(3, 1, &[p(x, if at_start { 1. } else { 0. }),
        p(x, if at_start { 0. } else { 1. })], &[0., 1.], &[2, 2], None)?)?;
    let section_eu = edge::edgeuses(b.brep(), section, None, None)?[1];
    b.set_edgeuse_fillet_geom(section_eu, Some(geom))?;
    let uv = |v| Point3::new(x, v, 0.);
    let authored = match form {
        "rational" => {
            let mut points = [uv(0.), uv(0.001), uv(0.003), uv(0.03), uv(1.)];
            let mut weights = [1., 0.75, 0.9, 0.85, 1.];
            if at_start {
                points.reverse();
                weights.reverse();
            }
            let knots = if at_start { [0., 0.98, 0.998, 1.] } else { [0., 0.002, 0.02, 1.] };
            spline(2, 2, &points, &knots, &[3, 1, 1, 3], Some(&weights))?
        }
        "polyline" => spline(2, 1, &[uv(0.), uv(0.001), uv(0.015), uv(0.1), uv(1.)],
            &[0., 0.02, 0.35, 0.5, 1.], &[2, 1, 1, 1, 2], None)?,
        "corner" => spline(2, 2, &[uv(0.), uv(0.001), uv(0.012), uv(0.033), uv(0.1), uv(1.)],
            &[0., 0.2, 0.5, 1.], &[3, 2, 1, 3], None)?,
        _ => {
            let points = if at_start { [uv(1.), uv(0.)] } else { [uv(0.), uv(1.)] };
            spline(2, 1, &points, &[0., 1.], &[2, 2], None)?
        }
    };
    b.set_edgeuse_uv_curve(section_eu, Some(authored.clone()), true, true)?;

    let mut target = Brep::new();
    target.set_tolerance(0.001);
    b.trim_rail_curves_with_solver(k, geom, solver_id, &FilletSolver::new(1e-8, 1e-3, 1e-6), &target)?;
    let rail = edge::curve(b.brep(), path)?.ok_or("missing trimmed rail")?;
    let domain = rail.natural_interval();
    let section_uv = b.brep().edgeuse(section_eu)?.uv_trim_curve.as_ref().ok_or("missing section trim")?;
    let mut values = vec![domain.min(), domain.max(), b.brep().vertex(first[index])?.point.x];
    for t in [0., 0.001, 0.015, 0.5, 0.985, 0.999, 1.] {
        let before = authored.evaluate_point(k, t)?;
        let after = section_uv.evaluate_point(k, t)?;
        values.extend([before.x, before.y, after.x, after.y]);
    }
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
    Ok(())
}

fn make_vertex(k: &Kernel, b: &mut FilletBrep, p: Point3) -> solidcore::Result<VertexId> {
    let id = b.brep_mut().add_vertex(p)?;
    let mut record = FilletVertex::new(k, None);
    record.set_status(FilStatus::Processed);
    b.insert_fillet_vertex(id, record);
    Ok(id)
}

fn make_edge(b: &mut FilletBrep, ends: [VertexId; 2], curve: Curve) -> solidcore::Result<EdgeId> {
    let id = b.make_fillet_edge(Some(ends[0]), Some(ends[1]), None)?;
    let data = b.brep_mut().edge_mut(id)?;
    data.interval = Extent1d::from_min_max(curve.natural_interval().min(), curve.natural_interval().max());
    data.tolerance = 1e-9;
    data.curve = Some(curve);
    Ok(id)
}

fn spline(dim: u64, degree: usize, points: &[Point3], knots: &[f64], multiplicities: &[usize], weights: Option<&[f64]>)
    -> solidcore::Result<Curve>
{
    Ok(Curve::from(BSplineCurve::create_canonical(&CanonicalData {
        dim, degree, control_points: points, form: BSplineCurveForm::Unspecified, knot_multiplicities: multiplicities,
        knots, knot_type: KnotType::Unspecified, weights, trim: None,
    })?))
}

fn p(u: f64, v: f64) -> Point3 {
    Point3::new(u, v, 1.)
}
