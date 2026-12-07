use solidcore::{Brep, Kernel, Point3, Vec3};
use solidcore::curve::{curve::Curve, line::Line};
use solidcore::geom::extent1d::Extent1d;
use solidcore::nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as NurbCurve, math::CPoint};
use solidcore::primitive::api_curves::create_circle;
use solidcore::sweep::trans_sweep_geometry::TranslationalSweepGeometry;
use solidcore::topology::{brep::p5::create_wire_edge_from_curve, edge};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    for name in ["trimmed-rational", "closed-circle", "parallel", "interior-tangent", "short-length", "above-threshold", "below-body-tolerance"] {
        let curve = match name {
            "trimmed-rational" => polynomial(vec![CPoint::new(0.0, 0.0, 0.0, 1.0),
                CPoint::new(1.2, 1.2, 0.6, 0.6), CPoint::new(5.0, 0.0, 2.0, 1.0)])?,
            "interior-tangent" => polynomial(vec![CPoint::new(0.0, 0.0, 0.0, 1.0),
                CPoint::new(1.0, 0.0, 2.0, 1.0), CPoint::new(2.0, 0.0, 0.0, 1.0)])?,
            "closed-circle" => Curve::from(create_circle(Point3::ZERO, 2.0)?),
            _ => Curve::from(Line::create_line_segment(3, Point3::ZERO, Vec3::new(2.0, 0.0, 0.0), None)?),
        };
        let range = if name == "trimmed-rational" { Extent1d::from_min_max(0.2, 0.8) } else { curve.natural_interval() };
        let mut body = Brep::new_with_infinite_region()?;
        let edge = create_wire_edge_from_curve(&mut kernel, &mut body, curve, range)?;
        let first = edge::start_vertex(&body, edge)?.ok_or("wire has no start")?;
        let last = edge::end_vertex(&body, edge)?.ok_or("wire has no end")?;
        let threshold_case = matches!(name, "short-length" | "above-threshold");
        let tiny = name == "below-body-tolerance";
        body.edge_mut(edge)?.tolerance = if tiny { 0.0 } else { 0.01 };
        body.vertex_mut(first)?.tolerance = if tiny { 0.0 } else if threshold_case { 0.25 } else { 0.015 };
        if first != last {
            body.vertex_mut(last)?.tolerance = if tiny { 0.0 } else { 0.02 };
        }
        let shift = match name {
            "trimmed-rational" => Vec3::new(0.1, -0.3, 3.0),
            "parallel" | "interior-tangent" => Vec3::X,
            "short-length" => Vec3::Z * 0.5,
            "above-threshold" => Vec3::Z * 0.5001,
            "below-body-tolerance" => Vec3::Z * 4e-6,
            _ => Vec3::Z * 3.0,
        };
        let mut operation = TranslationalSweepGeometry::new(shift);
        operation.base.make_analytics = false;
        match operation.edge_sweep_higher(&kernel, &body, edge) {
            Ok(result) => {
                let domain = result.surface.natural_uv_domain_with_nurb(&kernel)?;
                let normal = result.start_normal;
                let rail = result.start_vertex_curve;
                let end_tol = result.end_vertex_curve.map_or(0.0, |i| result.curve_tolerances[i]);
                print!("{name}\t1\t{}\t{:.17}\t{:.17}\t{end_tol:.17}\t{:.17}\t{:.17}\t{:.17}",
                    u8::from(result.end_vertex_curve.is_some()), result.face_tolerance, result.curve_tolerances[rail],
                    normal.x, normal.y, normal.z);
                for (u, v) in [(0.0, 0.0), (0.0, 1.0), (1.0, 0.0), (1.0, 1.0), (0.5, 0.5)] {
                    let point = result.surface.evaluate_point(&kernel, domain.evaluate(u, v))?;
                    print!("\t{:.17}\t{:.17}\t{:.17}", point.x, point.y, point.z);
                }
                println!();
            }
            Err(error) => {
                if matches!(name, "trimmed-rational" | "closed-circle" | "above-threshold" | "below-body-tolerance") {
                    return Err(format!("{name}: {error}").into());
                }
                println!("{name}\t0");
            }
        }
    }
    Ok(())
}

fn polynomial(controls: Vec<CPoint>) -> Result<Curve, Box<dyn Error>> {
    let curve = NurbCurve::new(controls, 2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0])?;
    Ok(Curve::from(BSplineCurve::from_nurb(curve, 3, false)))
}
