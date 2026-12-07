use solidcore::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletSolverId, FilletVertex,
};
use solidcore::blend::fillet_solver::p1::{FilletExecutiveRef, FilletSolver};
use solidcore::curve::curve::Curve;
use solidcore::geom::extent1d::Extent1d;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use solidcore::surface::surface::Surface;
use solidcore::topology::{edge, edgeuse::p1 as eu, Edge, EdgeId, Face, FaceId, VertexId};
use solidcore::{Brep, Kernel, Point2, Point3, Vec3};
use std::error::Error;

const TOL: f64 = 1e-6;

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "cliff side reference worker panicked")??;
    Ok(())
}

fn capture() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let mut target = Brep::new();
    let (side_edge, side_face) = add_side(&mut target)?;
    for key in [
        "reuse", "extend", "forward", "reverse", "two-crossings",
        "existing-split", "projected-opposite", "missing-contact",
    ] {
        observe(&k, &target, side_edge, side_face, key)?;
    }
    Ok(())
}

fn observe(k: &Kernel, target: &Brep, side_edge: EdgeId, side_face: FaceId, key: &str) -> Result<(), Box<dyn Error>> {
    let trim_face = key == "reuse";
    let reverse = key == "reverse";
    let existing = key == "existing-split";
    let other_x = 0.9;
    let start_x = 0.15;
    let y = match key { "reuse" => 1.25, "missing-contact" => 2.75, _ => 2.25 };
    let mut b = FilletBrep::new();
    let corner = make_vertex(k, &mut b, Point3::new(start_x, 0., 0.), key != "extend")?;
    let end = make_vertex(k, &mut b, Point3::new(other_x, 0., 0.), false)?;
    let ends = if reverse { [end, corner] } else { [corner, end] };
    let rail = make_edge(&mut b, ends, FilletEdgeType::CliffRail, None)?;
    let mut cross = None;
    let mut split = None;
    if key != "extend" {
        let points = match key {
            "two-crossings" => vec![Point3::new(0.25, y, 1.), Point3::new(0.45, y, -3.), Point3::new(0.65, y, 1.)],
            "reverse" => vec![Point3::new(0.25, y, 1.), Point3::new(0.25, y, -1.)],
            _ => vec![Point3::new(0.25, y, -1.), Point3::new(0.25, y, 1.)],
        };
        let curve = spline(3, &points, [2., 5.])?;
        let t = match key { "reverse" => 2., "two-crossings" => 4.7, "projected-opposite" => 4.4, _ => 5. };
        let mut other = curve.evaluate_point(k, t)?;
        if key == "projected-opposite" { other += 0.02 * Vec3::X; }
        let opposite = make_vertex(k, &mut b, other, false)?;
        let section_ends = if reverse { [opposite, corner] } else { [corner, opposite] };
        let section = make_edge(&mut b, section_ends, FilletEdgeType::CrossSection, Some(curve))?;
        let first = eu::primary_edgeuse(b.brep(), section)?.ok_or("missing primary section use")?;
        let second = eu::mate(b.brep(), first)?.ok_or("missing section mate")?;
        b.set_edgeuse_uv_curve(first, Some(spline(2, &[Point3::new(4., -1., 0.), Point3::new(5., 1., 0.)], [2., 5.])?), true, true)?;
        b.set_edgeuse_uv_curve(second, Some(spline(2, &[Point3::new(-2., 1., 0.), Point3::new(-4., 0., 0.)], [2., 5.])?), false, true)?;
        cross = Some((section, first, second));
        if existing {
            let foot_point = Point3::new(start_x, 0., 0.);
            let foot = make_vertex(k, &mut b, foot_point, false)?;
            let old = spline(3, &[foot_point, Point3::new(0.25, y, 0.)], [0., 1.])?;
            split = Some(make_edge(&mut b, [foot, corner], FilletEdgeType::SplitFace, Some(old))?);
        }
    }
    let mut solver = FilletSolver::new(TOL, 1e-3, TOL);
    solver.executive = Some(FilletExecutiveRef);
    let patch = match solver.create_cliff_roll_over_side_fg(k, target, &mut b, FilletSolverId(0), rail, side_edge, side_face, trim_face, 0.5) {
        Ok(patch) => patch,
        Err(error) if key == "missing-contact" && !error.is_unported() => {
            row(key, &[0.]);
            return Ok(());
        }
        Err(error) => return Err(format!("{key}: {error:?}").into()),
    };
    let surface = if let Some(patch) = patch {
        b.geom(patch)?.fillet_surface(None)?.ok_or("missing side patch support")?
    } else {
        target.face(side_face)?.surface.as_ref().ok_or("missing original side support")?
    };
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let mut values = vec![1.];
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for u in [domain.min().x, domain.max().x] {
        for v in [domain.min().y, domain.max().y] {
            let point = surface.evaluate_point(k, Point2::new(u, v))?;
            lo[0] = lo[0].min(point.x);
            lo[1] = lo[1].min(point.y);
            hi[0] = hi[0].max(point.x);
            hi[1] = hi[1].max(point.y);
        }
    }
    values.extend([lo[0], lo[1], hi[0], hi[1]]);
    if let Some((section, first, second)) = cross {
        values.push(1.);
        let p = b.brep().vertex(corner)?.point;
        values.extend([p.x, p.y, p.z]);
        let c = edge::curve(b.brep(), section)?.ok_or("missing trimmed section")?;
        let range = c.natural_interval();
        values.extend([range.min(), range.max()]);
        samples(k, c, &mut values)?;
        for id in [first, second] {
            let uv = b.brep().edgeuse(id)?.uv_trim_curve.as_ref().ok_or("missing trimmed UV")?;
            let ivl = uv.natural_interval();
            values.extend([ivl.min(), ivl.max()]);
            samples(k, uv, &mut values)?;
        }
    } else {
        values.push(0.);
    }
    let split_edges = b.brep().edges().iter().filter_map(|(id, _)| {
        (b.fillet_edge(id).ok()?.fillet_edge_type() == FilletEdgeType::SplitFace).then_some(id)
    }).collect::<Vec<_>>();
    let new_splits: Vec<_> = split_edges.into_iter().filter(|id| Some(*id) != split).collect();
    values.push(new_splits.len() as f64);
    if let Some(id) = new_splits.first() {
        samples(k, edge::curve(b.brep(), *id)?.ok_or("missing split curve")?, &mut values)?;
    }
    if let Some(patch) = patch {
        values.push(1.);
        let id = b.geom(patch)?.rail(1).ok_or("missing new rail")?;
        samples(k, edge::curve(b.brep(), id)?.ok_or("missing new rail curve")?, &mut values)?;
    } else {
        values.push(0.);
    }
    row(key, &values);
    Ok(())
}

fn add_side(b: &mut Brep) -> solidcore::Result<(EdgeId, FaceId)> {
    let a = b.add_vertex(Point3::ZERO)?;
    let z = b.add_vertex(Vec3::X)?;
    let side = b.add_edge_record(Edge {
        interval: Extent1d::from_min_max(0., 1.),
        tolerance: TOL,
        curve: Some(spline(3, &[Point3::ZERO, Vec3::X], [0., 1.])?),
        ..Edge::new([a, z])
    })?;
    let shell = b.add_shell()?;
    let patch = BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 1, v_degree: 1, u_knots: &[0., 1.], v_knots: &[0., 2.],
        control_points: &[Point3::ZERO, Point3::new(0., 2., 0.), Vec3::X, Point3::new(1., 2., 0.)],
        form: BSplineSurfaceForm::Unspecified, u_multiplicities: &[2, 2], v_multiplicities: &[2, 2],
        knot_type: KnotType::Unspecified, weights: None, uv_domain: None,
    })?;
    let face = b.add_face_record(Face { surface: Some(Surface::from(patch)), ..Face::new(shell) })?;
    Ok((side, face))
}

fn make_vertex(k: &Kernel, b: &mut FilletBrep, p: Point3, is_corner: bool) -> solidcore::Result<VertexId> {
    let id = b.brep_mut().add_vertex(p)?;
    let mut record = FilletVertex::new(k, is_corner.then_some(FilletCornerId(0)));
    record.set_status(FilStatus::Processed);
    b.insert_fillet_vertex(id, record);
    Ok(id)
}

fn make_edge(b: &mut FilletBrep, ends: [VertexId; 2], kind: FilletEdgeType, curve: Option<Curve>) -> solidcore::Result<EdgeId> {
    let id = b.make_fillet_edge(Some(ends[0]), Some(ends[1]), None)?;
    b.fillet_edge_mut(id)?.set_fillet_edge_type(kind);
    if let Some(curve) = curve {
        let data = b.brep_mut().edge_mut(id)?;
        data.interval = curve.natural_interval();
        data.tolerance = TOL;
        data.curve = Some(curve);
    }
    Ok(id)
}

fn spline(dim: u64, points: &[Point3], knots: [f64; 2]) -> solidcore::Result<Curve> {
    Ok(Curve::from(BSplineCurve::create_canonical(&CanonicalData {
        dim, degree: points.len() - 1, control_points: points, form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &[points.len(), points.len()], knots: &knots,
        knot_type: KnotType::Unspecified, weights: None, trim: None,
    })?))
}

fn samples(k: &Kernel, curve: &Curve, values: &mut Vec<f64>) -> solidcore::Result<()> {
    let range = curve.natural_interval();
    for fraction in [0., 0.25, 0.5, 0.75, 1.] {
        let p = curve.evaluate_point(k, range.evaluate(fraction))?;
        values.extend([p.x, p.y, p.z]);
    }
    Ok(())
}

fn row(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
