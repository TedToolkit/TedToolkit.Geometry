use solidcore::{Brep, Kernel, Point3, Vec3};
use solidcore::curve::{curve::Curve, line::Line};
use solidcore::geom::{axis2_placement::Axis2Placement, extent1d::Extent1d};
use solidcore::nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as NurbCurve, math::CPoint};
use solidcore::sweep::rotational_sweep_geometry::RotationalSweepGeometry;
use solidcore::topology::{brep::p5::create_wire_edge_from_curve, edge};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    for (name, start, end, signed_angle) in [
        ("cylinder-quarter", [2.0, 0.0, 1.0], [2.0, 0.0, 4.0], 90.0_f64),
        ("negative-cone", [1.0, 0.0, 1.0], [3.0, 0.0, 4.0], -60.0),
        ("full-cylinder", [2.0, 0.0, 1.0], [2.0, 0.0, 4.0], 360.0),
        ("radial-sector", [3.0, 0.0, 2.0], [1.0, 0.0, 2.0], 120.0),
        ("radial-disk", [0.0, 0.0, 2.0], [3.0, 0.0, 2.0], 360.0),
        ("radial-annulus", [1.0, 0.0, 2.0], [3.0, 0.0, 2.0], 360.0),
        ("cone-tip", [0.0, 0.0, 0.0], [2.0, 0.0, 3.0], 90.0),
        ("axis-crossing", [-1.0, 0.0, 2.0], [1.0, 0.0, 2.0], 90.0),
        ("axis-edge", [0.0, 0.0, 1.0], [0.0, 0.0, 4.0], 90.0),
        ("curved-contact", [1.0, 0.0, 0.0], [1.0, 0.0, 3.0], 90.0),
        ("trimmed-meridian", [2.0, 0.0, 0.0], [3.0, 0.0, 3.0], 90.0),
        ("closed-meridian", [5.0, 0.0, 0.0], [5.0, 0.0, 0.0], 90.0),
    ] {
        let mut body = Brep::new_with_infinite_region()?;
        let curve = match name {
            "curved-contact" => quadratic(start, [-1.0, 0.0, 1.5, 1.0], end)?,
            "trimmed-meridian" => quadratic(start, [1.005, 0.0, 0.67, 0.67], end)?,
            "closed-meridian" => {
                use solidcore::nurbs::b_spline_curve::NurbCircleParam;
                let mut frame = Axis2Placement::IDENTITY;
                frame.set_canonical(Vec3::new(4.0, 0.0, 0.0), Vec3::X, Vec3::Z)?;
                Curve::from(BSplineCurve::create_circle_segment(3, &frame, 1.0, 0.0, 360.0, NurbCircleParam::Quadratic)?)
            }
            _ => Curve::from(Line::create_line_segment(3, v3(start), v3(end), None)?),
        };
        let range = if name == "trimmed-meridian" { Extent1d::from_min_max(0.2, 0.8) } else { curve.natural_interval() };
        let edge = create_wire_edge_from_curve(&mut kernel, &mut body, curve, range)?;
        let first = edge::start_vertex(&body, edge)?.ok_or("wire has no start")?;
        let last = edge::end_vertex(&body, edge)?.ok_or("wire has no end")?;
        body.edge_mut(edge)?.tolerance = 0.001;
        body.vertex_mut(first)?.tolerance = 0.002;
        if first != last {
            body.vertex_mut(last)?.tolerance = 0.003;
        }
        let axis = if signed_angle < 0.0 { -Vec3::Z } else { Vec3::Z };
        let mut operation = RotationalSweepGeometry::new(Point3::ZERO, axis, signed_angle.abs(), 1e-5);
        operation.base.make_analytics = false;
        let result = match operation.edge_sweep_higher(&kernel, &body, edge) {
            Ok(result) if result.surface.is_some() => result,
            Ok(_) => { println!("{name}\t0"); continue; }
            Err(error) if matches!(name, "axis-crossing" | "curved-contact") => {
                println!("{name}\t0");
                let _ = error;
                continue;
            }
            Err(error) => return Err(format!("{name}: {error}").into()),
        };
        let normal = result.normal.ok_or("sweep was missing a normal")?;
        let roles = [result.start_curve, result.far_end_curve, result.start_vert_curve, result.end_vert_curve];
        print!("{name}\t1\t{}\t{}\t{}\t{}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}",
            u8::from(roles[0].is_some()), u8::from(roles[1].is_some()), u8::from(roles[2].is_some()), u8::from(roles[3].is_some()),
            normal.x, normal.y, normal.z, result.face_tol,
            result.start_vert_edge_tol, result.end_vert_edge_tol);
        for index in roles.into_iter().flatten() {
            let curve = &result.trim_curves[index];
            for fraction in [0.0, 0.5, 1.0] {
                let parameter = curve.natural_interval().evaluate(fraction);
                let p = curve.evaluate_point(&kernel, parameter)?;
                print!("\t{:.17}\t{:.17}\t{:.17}", p.x, p.y, p.z);
            }
        }
        println!();
    }
    vertex_orbits(&kernel)
}

fn vertex_orbits(kernel: &Kernel) -> Result<(), Box<dyn Error>> {
    for (name, point, vertex_tol, origin, axis, angle) in [
        ("vertex-quarter", [2.0, 0.0, 3.0], 0.01, Vec3::ZERO, Vec3::Z, 90.0_f64),
        ("vertex-full-turn", [2.0, 0.0, 3.0], 0.01, Vec3::ZERO, Vec3::Z, 360.0),
        ("vertex-axis", [0.0, 0.0, 3.0], 0.0, Vec3::ZERO, Vec3::Z, 90.0),
        ("vertex-under-tolerance", [0.0625, 0.0, 3.0], 0.125, Vec3::ZERO, Vec3::Z, 90.0),
        ("vertex-at-tolerance", [0.125, 0.0, 3.0], 0.125, Vec3::ZERO, Vec3::Z, 90.0),
        ("vertex-oblique", [4.0, 0.5, 2.2], 0.01, Vec3::new(1.0, -1.0, 0.5), Vec3::new(0.0, -2.0, -1.0), 60.0),
    ] {
        let mut body = Brep::new();
        let vertex = body.add_vertex(v3(point))?;
        body.vertex_mut(vertex)?.tolerance = vertex_tol;
        let operation = RotationalSweepGeometry::new(origin, axis, angle, 1e-5);
        let Some((curve, tolerance)) = operation.vertex_sweep_higher(&body, vertex)? else {
            println!("{name}\t0");
            continue;
        };
        print!("{name}\t1\t{tolerance:.17}");
        for fraction in [0.0, 0.5, 1.0] {
            let p = curve.evaluate_point(kernel, curve.natural_interval().evaluate(fraction))?;
            print!("\t{:.17}\t{:.17}\t{:.17}", p.x, p.y, p.z);
        }
        println!();
    }
    Ok(())
}

fn quadratic(a: [f64; 3], b: [f64; 4], c: [f64; 3]) -> Result<Curve, Box<dyn Error>> {
    let controls = vec![CPoint::new(a[0], a[1], a[2], 1.0), CPoint::new(b[0], b[1], b[2], b[3]),
        CPoint::new(c[0], c[1], c[2], 1.0)];
    let curve = NurbCurve::new(controls, 2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0])?;
    Ok(Curve::from(BSplineCurve::from_nurb(curve, 3, false)))
}

fn v3([x, y, z]: [f64; 3]) -> Vec3 { Vec3::new(x, y, z) }
