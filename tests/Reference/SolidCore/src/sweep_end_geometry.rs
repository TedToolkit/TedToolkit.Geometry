use solidcore::{Brep, Kernel, Point2, Point3, Vec2, Vec3};
use solidcore::curve::{curve::Curve, line::Line};
use solidcore::geom::{extent1d::Extent1d, extent2d::Extent2d};
use solidcore::nurbs::{b_spline_curve::BSplineCurve, b_spline_surface_n_lib::p2::OrientType,
    crv_basic::Curve as NurbCurve, math::CPoint};
use solidcore::surface::{plane::Plane, surface::Surface};
use solidcore::sweep::{rotational_sweep_geometry::RotationalSweepGeometry, trans_sweep_geometry::TranslationalSweepGeometry};
use solidcore::topology::{brep::p5::create_wire_edge_from_curve, brep_constructor::BrepConstructor, edge};
use std::error::Error;

const MODEL_TOLERANCE: f64 = 1e-5;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    vertices()?;
    edges(&mut kernel)?;
    face_supports(&mut kernel)
}

fn vertices() -> Result<(), Box<dyn Error>> {
    for (name, point, tolerance, length) in [
        ("vertex-translate-at-limit", Vec3::new(3.0, -2.0, 1.0), 0.25, 0.5),
        ("vertex-translate-short", Vec3::new(3.0, -2.0, 1.0), 0.25, 0.499),
        ("vertex-translate-zero", Vec3::ZERO, 0.0, 0.0),
    ] {
        let mut body = Brep::new();
        let vertex = body.add_vertex(point)?;
        body.vertex_mut(vertex)?.tolerance = tolerance;
        let operation = TranslationalSweepGeometry::new(Vec3::Z * length);
        if let Ok((point, tolerance)) = operation.vertex_sweep_same(&body, vertex) {
            print!("{name}\t1\t{tolerance:.17}");
            print_point(point);
            if let Ok((line, _)) = operation.vertex_sweep_higher(&body, vertex) {
                print!("\t1");
                print_point(line.evaluate(0.0, 0)[0]);
                print_point(line.evaluate(1.0, 0)[0]);
            } else {
                print!("\t0");
            }
            println!();
        } else {
            println!("{name}\t0");
        }
    }
    for (name, point, axis, angle, tolerance) in [
        ("vertex-negative-rotation", Vec3::new(2.0, 0.0, 3.0), -Vec3::Z, 90.0, 0.01),
        ("vertex-stationary-rotation", Vec3::new(0.0, 0.0, 3.0), Vec3::Z, 90.0, 0.2),
        ("vertex-full-rotation", Vec3::new(2.0, 0.0, 3.0), Vec3::Z, 360.0, 0.2),
    ] {
        let mut body = Brep::new();
        let vertex = body.add_vertex(point)?;
        body.vertex_mut(vertex)?.tolerance = tolerance;
        let operation = RotationalSweepGeometry::new(Point3::ZERO, axis, angle, MODEL_TOLERANCE);
        if let Ok((point, tolerance)) = operation.vertex_sweep_same(&body, vertex) {
            print!("{name}\t1\t{tolerance:.17}");
            print_point(point);
            println!();
        } else {
            println!("{name}\t0");
        }
    }
    Ok(())
}

fn edges(kernel: &mut Kernel) -> Result<(), Box<dyn Error>> {
    for name in ["edge-translate-at-limit", "edge-translate-short", "edge-translate-rational", "edge-translate-signed",
        "edge-rotate-trimmed", "edge-rotate-crossing", "edge-rotate-axial", "edge-rotate-full"] {
        let (a, b) = match name {
            "edge-rotate-axial" => (Vec3::Z, Vec3::Z * 3.0),
            "edge-rotate-crossing" => (-Vec3::X, Vec3::X),
            _ => (Vec3::X, Vec3::new(3.0, 0.0, 1.0)),
        };
        let domain = Extent1d::from_min_max(0.0, 1.0);
        let curve = if matches!(name, "edge-translate-rational" | "edge-translate-signed" | "edge-rotate-full") {
            let weight = if name == "edge-translate-signed" { -0.25 } else { 0.625 };
            let nurb = NurbCurve::new(vec![CPoint::new(1.0, 0.0, 0.0, 1.0), CPoint::new(2.0 * weight, 2.0 * weight, 0.0, weight),
                CPoint::new(3.0, 0.0, 1.0, 1.0)], 2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0])?;
            Curve::from(BSplineCurve::from_nurb(nurb, 3, false))
        } else {
            Curve::from(Line::create_line_segment(3, a, b, Some(&domain))?)
        };
        let interval = Extent1d::from_min_max(0.2, 0.8);
        let mut body = Brep::new_with_infinite_region()?;
        let edge = create_wire_edge_from_curve(kernel, &mut body, curve, interval)?;
        body.edge_mut(edge)?.tolerance = if matches!(name, "edge-rotate-axial" | "edge-rotate-full") { 1e-6 } else { 0.125 };
        let first = edge::start_vertex(&body, edge)?.ok_or("wire has no start vertex")?;
        // The copy's tolerance threshold comes from the edge alone.
        body.vertex_mut(first)?.tolerance = 1.0;
        let result = if name.starts_with("edge-translate") {
            let shift = if name == "edge-translate-short" { 0.249 } else { 0.25 };
            TranslationalSweepGeometry::new(Vec3::Z * shift).edge_sweep_same(kernel, &body, edge)
        } else {
            let angle = if name == "edge-rotate-full" { 360.0 } else { 90.0 };
            RotationalSweepGeometry::new(Point3::ZERO, Vec3::Z, angle, MODEL_TOLERANCE).edge_sweep_same(kernel, &body, edge)
        };
        if let Ok((curve, tolerance)) = result {
            print!("{name}\t1\t{tolerance:.17}");
            for t in [0.2, 0.5, 0.8] {
                print_point(curve.evaluate_point(kernel, t)?);
            }
            println!();
        } else {
            println!("{name}\t0");
        }
    }
    Ok(())
}

fn face_supports(kernel: &mut Kernel) -> Result<(), Box<dyn Error>> {
    let domain = Extent2d::from_bounds(-1.0, -0.5, 2.0, 3.0);
    let mut builder = BrepConstructor::new();
    builder.start_brep(kernel, 10.0)?;
    builder.start_shell()?;
    let face = builder.start_face(OrientType::Same)?;
    builder.set_face_surface(Surface::from(Plane::new(Vec3::new(1.0, 2.0, 3.0), Vec3::X, Vec3::Y,
        Vec2::new(2.0, 0.5), &domain)), &domain)?;
    builder.end_face()?;
    builder.end_shell(kernel, false)?;
    let mut body = builder.end_brep()?;
    body.face_mut(face)?.tolerance = 0.125;
    for (name, amount) in [("face-translate-at-limit", 0.25), ("face-translate-short", 0.249),
        ("face-negative-rotation", 90.0), ("face-full-rotation", 360.0)] {
        let surface = if name.starts_with("face-translate") {
            TranslationalSweepGeometry::new(Vec3::Z * amount).face_sweep_same(kernel, &body, face).ok()
        } else {
            RotationalSweepGeometry::new(Point3::ZERO, -Vec3::Z, amount, MODEL_TOLERANCE).face_sweep_same(kernel, &body, face)?
        };
        if let Some((surface, tolerance)) = surface {
            print!("{name}\t1\t{tolerance:.17}");
            for (u, v) in [(-1.0, -0.5), (0.5, 1.0), (2.0, 3.0)] {
                print_point(surface.evaluate_point(kernel, Point2::new(u, v))?);
            }
            println!();
        } else {
            println!("{name}\t0");
        }
    }
    Ok(())
}

fn print_point(point: Point3) { print!("\t{:.17}\t{:.17}\t{:.17}", point.x, point.y, point.z); }
