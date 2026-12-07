use solidcore::blend::fillet_geom::p1::{FilletBrep, FilletEdgeType, FilletGeom, FilletGeomType, FilletVertex};
use solidcore::blend::fillet_solver::p1::{split_rail_along, RetainedRailOwnership};
use solidcore::curve::curve::Curve;
use solidcore::geom::attribute::AttributeStore;
use solidcore::geom::extent1d::Extent1d;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::primitive::api_curves::create_line_segment;
use solidcore::topology::{edge, Edge, EdgeId};
use solidcore::{Brep, Kernel, Point3};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    for key in ["straight", "curved", "before-gap", "whole", "deviating", "duplicate", "reverse-line"] {
        compare(&mut k, key)?;
    }
    Ok(())
}

fn compare(k: &mut Kernel, key: &str) -> Result<(), Box<dyn Error>> {
    let samples = [Point3::new(0., 0., 2.), Point3::new(4., 1., 2.), Point3::new(8., 0., 2.)];
    let curve = match key {
        "curved" => spline(&samples, 3, 2., 10.)?,
        "reverse-line" => Curve::from(create_line_segment(samples[0], samples[2])?),
        _ => spline(&[samples[0], samples[2]], 3, 2., 10.)?,
    };
    let range = curve.natural_interval();
    let [a, b, c, d] = [0., 0.25, 0.625, 1.].map(|s| range.evaluate(s));
    let mut pseudo = FilletBrep::new();
    let start = pseudo.brep_mut().add_vertex(samples[0])?;
    let end = pseudo.brep_mut().add_vertex(samples[2])?;
    pseudo.insert_fillet_vertex(start, FilletVertex::new(k, None));
    pseudo.insert_fillet_vertex(end, FilletVertex::new(k, None));
    let geom = pseudo.add_geom(FilletGeom::new(k, None, FilletGeomType::Default)?);
    let rail = pseudo.make_fillet_edge(Some(start), Some(end), None)?;
    pseudo.fillet_edge_mut(rail)?.set_fillet_edge_type(FilletEdgeType::Rail);
    pseudo.geom_mut(geom)?.set_rail(0, Some(rail));
    let tolerance = 9e-8;
    {
        let edge = pseudo.brep_mut().edge_mut(rail)?;
        edge.curve = Some(curve.clone());
        edge.interval = range;
        edge.tolerance = tolerance;
    }

    let uses = edge::edgeuses(pseudo.brep(), rail, None, None)?;
    pseudo.set_edgeuse_fillet_geom(uses[1], Some(geom))?;
    pseudo.set_edgeuse_uv_curve(uses[0], Some(spline(&[Point3::new(0., 0.5, 0.), Point3::new(1., 0.5, 0.)],
        2, a, d)?), true, true)?;
    pseudo.set_edgeuse_uv_curve(uses[1], Some(spline(&[Point3::new(a, 1., 0.), Point3::new(d, 1., 0.)],
        2, a, d)?), true, true)?;

    let mut candidates = Brep::new();
    let last = add_piece(k, &mut candidates, curve.clone(), c, d, false)?;
    let mid = match key {
        "before-gap" => add_piece(k, &mut candidates, curve.clone(), b + (c - b) / 16., c, false)?,
        "deviating" => {
            let p = curve.evaluate_point(k, b)?;
            let q = curve.evaluate_point(k, c)?;
            let bowed = spline(&[p, Point3::new((p.x + q.x) / 2., 0.125, p.z), q], 3, b, c)?;
            add_piece(k, &mut candidates, bowed, b, c, false)?
        }
        _ => add_piece(k, &mut candidates, curve.clone(), b, c, key == "reverse-line")?,
    };
    let first = add_piece(k, &mut candidates, curve.clone(), a, b, false)?;
    let mut ids = vec![last, mid, first];
    if key == "whole" {
        ids.push(add_piece(k, &mut candidates, curve.clone(), a, d, false)?);
    }
    if key == "duplicate" {
        ids.push(add_piece(k, &mut candidates, curve.clone(), b, c, false)?);
    }

    let Some(pieces) = pseudo.fillet_brep_pieces_along(k, rail, &candidates, &ids)? else {
        row(key, &[0.]);
        return Ok(());
    };

    let mut attributes = AttributeStore::default();
    let rails = RetainedRailOwnership::with_context(k, &mut pseudo, &mut attributes, |k, pseudo, ownership|
        split_rail_along(k, pseudo, ownership, geom, rail, &pieces))?;
    let mut partition = vec![(rails.len() + 1) as f64, tolerance];
    for (i, id) in std::iter::once(rail).chain(rails).enumerate() {
        let param = edge::interval(pseudo.brep(), id)?;
        let [lo, hi] = [param.min(), param.max()];
        let [start, end] = pseudo.brep().edge(id)?.vertices;
        let section = edge::curve(pseudo.brep(), id)?.ok_or("missing spatial rail")?;
        let midpoint = section.evaluate_point(k, param.evaluate(0.5))?;
        let start_data = pseudo.brep().vertex(start)?;
        let end_data = pseudo.brep().vertex(end)?;
        if i > 0 && !pseudo.fillet_vertex(start)?.is_processed() {
            return Err("the split vertex was not processed".into());
        }
        partition.extend([lo, hi, start_data.point.x, start_data.point.y, end_data.point.x, end_data.point.y,
            midpoint.x, midpoint.y, end_data.tolerance, edge::tolerance(pseudo.brep(), id)?]);
        for side in [false, true] {
            let mut found = false;
            for occurrence in edge::edgeuses(pseudo.brep(), id, None, None)? {
                if (pseudo.fillet_edgeuse(occurrence)?.fillet_geom() == Some(geom)) != side {
                    continue;
                }
                let uv = pseudo.brep().edgeuse(occurrence)?.uv_trim_curve.as_ref().ok_or("missing rail UV")?;
                let r = uv.natural_interval();
                let point = uv.evaluate_point(k, param.evaluate(0.5))?;
                partition.extend([r.min(), r.max(), point.x, point.y]);
                found = true;
                break;
            }
            if !found {
                return Err("missing rail occurrence".into());
            }
        }
    }
    row(key, &partition);
    Ok(())
}

fn add_piece(k: &Kernel, body: &mut Brep, mut curve: Curve, lo: f64, hi: f64, reverse: bool) -> solidcore::Result<EdgeId> {
    let interval = Extent1d::from_min_max(lo, hi);
    let a = curve.evaluate_point(k, lo)?;
    let b = curve.evaluate_point(k, hi)?;
    let (start, end, interval) = if reverse {
        curve = Curve::from(create_line_segment(b, a)?);
        (b, a, curve.natural_interval())
    } else {
        (a, b, interval)
    };
    let start = body.add_vertex(start)?;
    let end = body.add_vertex(end)?;
    body.add_edge_record(Edge { vertices: [start, end], edgeuses: Vec::new(), interval, tolerance: 1e-7, curve: Some(curve) })
}

fn spline(points: &[Point3], dim: u64, lo: f64, hi: f64) -> solidcore::Result<Curve> {
    let n = points.len();
    Ok(Curve::from(BSplineCurve::create_canonical(&CanonicalData {
        dim, degree: n - 1, control_points: points, form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &[n, n], knots: &[lo, hi], knot_type: KnotType::Unspecified, weights: None, trim: None,
    })?))
}

fn row(key: &str, numbers: &[f64]) {
    print!("{key}");
    for x in numbers {
        print!("\t{x:0.17e}");
    }
    println!();
}
