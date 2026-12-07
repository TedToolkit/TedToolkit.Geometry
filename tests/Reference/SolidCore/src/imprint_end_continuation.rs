use solidcore::{
    Brep, Kernel, Point3, Result, Vec3,
    curve::{curve::p2::{Curve, CurveKind}, ellipse::{Ellipse, EllipseOptions}, line::Line},
    geom::{attribute::ObjectKey, axis2_placement::Axis2Placement, extent1d::Extent1d, tol::are_same},
    intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind as Kind, PointClassType, PointClassification},
    math::EFF_ZERO,
    nurbs::b_spline_curve::p1::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
    surface::{cone::Cone, plane::Plane, surface::Surface, volume::Volume},
    topology::proto_topology::p1::proto::{EdgeDefinition, ProtoTopology, ProtoTopologyManager, VertexDefinition},
};

include!(concat!(env!("OUT_DIR"), "/imprint_end_continuation.rs"));

fn main() -> Result<()> {
    let k = Kernel::default();
    let cubic = spline(3, &[0., 1., 2., 3.], &[4, 1, 1, 4], &[
        Point3::ZERO, Point3::new(1., 2., 0.), Point3::new(2.5, 1., 1.),
        Point3::new(3., -1., 0.5), Point3::new(4.5, 0.5, -1.), Point3::new(5., 2., 0.),
    ], None)?;
    let rational = spline(2, &[0., 1.], &[3, 3], &[
        Point3::ZERO, Point3::new(1., 2., 0.), Point3::new(3., 0., 0.5),
    ], Some(&[1., 0.7, 1.4]))?;
    for (label, curve, at_end, parameter) in [
        ("cubic-start", &cubic, false, -0.04), ("cubic-end", &cubic, true, 3.04),
        ("rational-start", &rational, false, -0.025), ("rational-end", &rational, true, 1.025),
    ] {
        emit(label, &k, &extended_curve(&k, curve, at_end, parameter).unwrap())?;
    }
    let diagonal = spline(1, &[0.02, 0.98], &[2, 2], &[Point3::new(0.02, 0.02, 0.), Point3::new(0.98, 0.98, 0.)], None)?;
    let lower = extended_curve(&k, &diagonal, false, 0.).unwrap();
    let finished = extended_curve(&k, &lower, true, 1.).unwrap();
    emit("diagonal", &k, &finished)?;
    let line_domain = Extent1d::from_min_max(0.02, 0.98);
    let line = Curve::from(Line::create_line_segment(
        3, Point3::new(0.02, 0.02, 0.), Point3::new(0.98, 0.98, 0.), Some(&line_domain),
    )?);
    let lower = extended_curve(&k, &line, false, 0.).unwrap();
    let finished = extended_curve(&k, &lower, true, 1.).unwrap();
    assert!(matches!(finished.kind(), CurveKind::Line(_)));
    emit("analytic-diagonal", &k, &finished)?;
    for (label, at_end, points, weights) in [
        ("pole-start", false, [0.01, 0.5, 0.9], [1., 0.8, 1.2]),
        ("pole-end", true, [0.9, 0.5, 0.01], [1.2, 0.8, 1.]),
    ] {
        for (suffix, u_offset, v, uv) in [("spatial", 0., 0., false), ("first", 0., 0.4, true), ("second", 0.25, 0.4, true)] {
            let old = points.map(|p| Point3::new(p + u_offset, v, 0.));
            let curve = spline(2, &[0., 1.], &[3, 3], &old, Some(&weights))?;
            let repaired = curve_with_end_point(&curve, at_end, Point3::new(u_offset, v, 0.)).unwrap();
            let key = if uv { format!("{label}-{suffix}") } else { label.to_owned() };
            emit(&key, &k, &repaired)?;
        }
    }
    for (name, reversed, at_end, start) in [
        ("circle-start", false, false, 10.),
        ("circle-end", false, true, 10.),
        ("circle-reversed-start", true, false, 10.),
        ("circle-reversed-end", true, true, 10.),
        ("circle-outside", false, false, 0.),
    ] {
        let circle = Ellipse::new_circle(
            &k, Point3::new(1., 1., 0.), Vec3::X, Vec3::Y,
            Extent1d::from_min_max(start, start + 90.), 2.,
            &EllipseOptions { inside_out: reversed, ..Default::default() },
        )?;
        emit_conic(&k, name, circle, at_end, 0.01)?;
    }
    let ellipse = Ellipse::new(
        &k, Point3::new(0., 0., 1.), Vec3::X, Vec3::Z,
        Extent1d::from_min_max(-30., 60.), 3., 1.5, &EllipseOptions::default(),
    )?;
    emit_conic(&k, "ellipse-end", ellipse, true, 0.02)?;
    emit_section_vertices(&k)?;
    emit_cylinder_plane_conics(&k)?;
    Ok(())
}

fn emit_cylinder_plane_conics(k: &Kernel) -> Result<()> {
    let axis = Axis2Placement::new(Vec3::ZERO, Vec3::X, Vec3::Y);
    let cylinder = Surface::from(Cone::create_canonical(k, &axis, 3., 3., 12., false, false)?);
    let first = cylinder.natural_uv_domain_with_nurb(k)?;
    for (name, tilt) in [("cylinder-circle-discovery", 0.), ("cylinder-ellipse-discovery", 0.5)] {
        let plane = Surface::from(Plane::create_canonical(&Axis2Placement::new(
            Point3::new(0., 0., 5.), Vec3::new(1., 0., tilt), Vec3::Y,
        ))?);
        let second = plane.natural_uv_domain_with_nurb(k)?;
        let hit = cylinder.global_surface_intersect(k, &first, &plane, &second, [true, true], Some(1e-6), None)?;
        assert_eq!(hit.curves_3d.len(), 1);
        let CurveKind::Ellipse(conic) = hit.curves_3d[0].kind() else { panic!("Expected a native conic."); };
        let origin = conic.position().origin();
        println!("{name}\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            u8::from(conic.is_circle_class()), conic.x_radius(), conic.y_radius(), origin.x, origin.y, origin.z);
    }
    Ok(())
}

#[derive(Clone, Copy, PartialEq)]
struct Handle(usize, Kind);

impl ClassObject for Handle {
    fn class_kind(&self) -> Kind { self.1 }
}

struct EndpointGeometry(Curve);

impl ClassGeometry<Handle> for EndpointGeometry {
    fn curve(&self, _: Handle) -> Option<&Curve> { Some(&self.0) }
    fn surface(&self, _: Handle) -> Option<&Surface> { None }
    fn volume(&self, _: Handle) -> Option<&Volume> { None }
    fn point(&self, _: Handle) -> Option<Point3> { None }
}

impl ProtoTopology<Handle> for EndpointGeometry {
    fn vertex_use_faces(&self, vertex: Handle) -> Result<Vec<Option<Handle>>> {
        Ok(if vertex.0 == 2 { vec![] } else { vec![Some(Handle(0, Kind::Face)), Some(Handle(1, Kind::Face))] })
    }
    fn edge_use_faces(&self, _: Handle) -> Result<Vec<Option<Handle>>> { Ok(vec![]) }
    fn edge_start_vertex(&self, _: Handle) -> Result<Option<Handle>> { Ok(Some(Handle(1, Kind::Vertex))) }
    fn edge_other_vertex(&self, _: Handle, _: Option<Handle>) -> Result<Option<Handle>> { Ok(Some(Handle(3, Kind::Vertex))) }
    fn vertex_point(&self, vertex: Handle) -> Result<Point3> {
        Ok([Point3::ZERO, Point3::new(1., 1., 0.), Point3::new(0.02, 0.02, 0.), Point3::X][vertex.0])
    }
    fn edge_brep(&self, _: Handle) -> Result<Option<ObjectKey>> { Ok(None) }
    fn edge_faces(&self, _: Handle) -> Result<Vec<Handle>> { Ok(vec![]) }
}

fn emit_section_vertices(k: &Kernel) -> Result<()> {
    let body = Brep::new();
    let root = Handle(0, Kind::Other);
    let mut manager = ProtoTopologyManager::new(k, (root, &body), (root, &body), root, 1e-6, 0.05, -1.)?;
    let geometry = EndpointGeometry(spline(1, &[0., 1.], &[2, 2], &[Point3::ZERO, Point3::new(1., 1., 0.)], None)?);
    let vertex = manager.new_proto_vertex(Point3::ZERO, 1e-6)?;
    manager.add_proto_vertex(vertex);
    let mut classification = PointClassification::new(1e-6);
    classification.set_class_object(PointClassType::Point, Some(Handle(0, Kind::Point)));
    for (first, second) in [(1, Some(0)), (0, Some(1)), (2, Some(2)), (3, None)] {
        let mut definition = VertexDefinition::new(
            k, &geometry, &classification, &classification, Point3::ZERO, 1e-6, 1e-9, None,
        )?;
        definition.set_final_vertex(1, Some(Handle(first, Kind::Vertex)));
        definition.set_final_vertex(2, second.map(|id| Handle(id, Kind::Vertex)));
        let definition = manager.insert_vertex_definition(definition)?;
        manager.add_vertex_definition(vertex, definition)?;
    }
    for (name, source, min, at_start) in [
        ("endpoint-face", Handle(0, Kind::Face), 0.02, true),
        ("endpoint-tie", Handle(0, Kind::Face), 0.5, true),
        ("endpoint-last", Handle(0, Kind::Face), 0.02, false),
        ("endpoint-edge", Handle(0, Kind::Edge), 0.02, true),
        ("endpoint-missing", Handle(2, Kind::Face), 0.02, true),
    ] {
        let edge = manager.insert_edge_definition(EdgeDefinition::new(
            Some(Handle(0, Kind::Curve)), Extent1d::from_min_max(min, 0.98), source, Handle(1, Kind::Face),
            1e-6, None, None, None,
        ))?;
        print!("{name}");
        for side in [1, 2] {
            let picked = manager.proto_vertex_final_vertex(k, &geometry, vertex, side, edge, at_start)?;
            if let Some(id) = picked {
                let point = geometry.vertex_point(id)?;
                print!("\t1\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
            } else {
                print!("\t0\t0\t0\t0");
            }
        }
        println!();
    }
    Ok(())
}

fn emit_conic(k: &Kernel, name: &str, ellipse: Ellipse, at_end: bool, fraction: f64) -> Result<()> {
    let spline = ellipse.base();
    let natural = spline.natural_interval();
    let step = ellipse.step_interval();
    let parameter = if at_end { natural.max() + fraction * natural.length() }
        else { natural.min() - fraction * natural.length() };
    let (knots, multiplicities) = spline.knots(None)?;
    let (points, weights) = spline.control_polygon()?;
    let frame = ellipse.position();
    let origin = frame.origin();
    let axis_x = frame.x_axis();
    let axis_y = frame.y_axis();
    let circle = ellipse.is_circle_class();
    let reversed = ellipse.inside_out();
    let xr = ellipse.x_radius();
    let yr = ellipse.y_radius();
    print!("{name}-input\t{}\t{}\t{}\t{}\t{:.17e}\t{:.17e}\t{xr:.17e}\t{yr:.17e}",
        spline.degree()?, multiplicities.iter().sum::<usize>(), u8::from(circle), u8::from(reversed), step.min(), step.max());
    for value in [origin.x, origin.y, origin.z, axis_x.x, axis_x.y, axis_x.z, axis_y.x, axis_y.y, axis_y.z, parameter] {
        print!("\t{value:.17e}");
    }
    for (knot, multiplicity) in knots.iter().zip(multiplicities) {
        for _ in 0..multiplicity {
            print!("\t{knot:.17e}");
        }
    }
    for (point, weight) in points.iter().zip(weights) {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{weight:.17e}", point.x, point.y, point.z);
    }
    println!();
    let old = Curve::from(ellipse);
    let result = extended_curve(k, &old, at_end, parameter);
    if name == "circle-outside" {
        assert!(result.is_none());
        println!("{name}-angles\t0");
        return Ok(());
    }
    let continued = result.unwrap();
    let CurveKind::Ellipse(label) = continued.kind() else { panic!("continuation lost its conic type"); };
    assert_eq!((label.is_circle_class(), label.inside_out(), label.x_radius(), label.y_radius()), (circle, reversed, xr, yr));
    let step = label.step_interval();
    println!("{name}-angles\t1\t{:.17e}\t{:.17e}", step.min(), step.max());
    emit(name, k, &continued)
}

fn spline(degree: usize, knots: &[f64], mults: &[usize], controls: &[Point3], weights: Option<&[f64]>) -> Result<Curve> {
    Ok(Curve::from(BSplineCurve::create_canonical(&CanonicalData {
        dim: 3, degree, control_points: controls, form: BSplineCurveForm::Unspecified,
        knot_multiplicities: mults, knots, knot_type: KnotType::Unspecified, weights, trim: None,
    })?))
}

fn emit(label: &str, k: &Kernel, curve: &Curve) -> Result<()> {
    let interval = curve.natural_interval();
    print!("{label}\t{:.17e}\t{:.17e}", interval.min(), interval.max());
    for fraction in [0., 0.13, 0.37, 0.61, 0.89, 1.] {
        let t = interval.evaluate(fraction);
        let jet = curve.evaluate(k, t, 1, fraction == 1., false)?;
        print!("\t{t:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            jet[0].x, jet[0].y, jet[0].z, jet[1].x, jet[1].y, jet[1].z);
    }
    println!();
    Ok(())
}
