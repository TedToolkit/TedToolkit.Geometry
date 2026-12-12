use solidcore::{
    Brep, EdgeId, EntityRef, FaceId, Kernel, Point3, VertexId,
    curve::curve::Curve,
    geom::tol::USE_DEFAULT,
    intersect::{
        curve_class::CurveClassification,
        point_class::{ClassGeometry, ClassObject, ClassObjectKind, PointClassType},
    },
    nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::{CPoint, NOW}},
    query::face::p2::{CurveOnClassifyObjects, curve_on_classify},
    surface::{surface::Surface, volume::Volume},
    topology::{
        EdgeuseId, LoopId, VertexuseId, edge, edgeuse, face,
        brep::{p3::new_brep, sheet::face_on},
        face::p3::{FaceBreps, FaceIntersectOptions, face_intersect_breps},
    },
};

#[allow(dead_code)]
#[path = "trimmed_face_silhouettes.rs"]
mod fixture;

#[path = "closed_face_sections.rs"]
mod closed_sections;

#[path = "inner_loop_sections.rs"]
mod inner_sections;

#[path = "spatial_loop_orientation.rs"]
mod spatial_orientation;
#[path = "periodic_face_seams.rs"]
mod periodic_seams;
#[path = "edge_use_binormals.rs"]
mod edge_use_binormals;

#[derive(Clone, Copy, PartialEq)]
enum Handle {
    Source,
    Topology(EntityRef),
    EdgeCurve(EdgeId),
    Trim(EdgeuseId),
    Surface(FaceId),
}

impl ClassObject for Handle {
    fn class_kind(&self) -> ClassObjectKind {
        match self {
            Self::Source | Self::EdgeCurve(_) | Self::Trim(_) => ClassObjectKind::Curve,
            Self::Surface(_) => ClassObjectKind::Surface,
            Self::Topology(EntityRef::Face(_)) => ClassObjectKind::Face,
            Self::Topology(EntityRef::Edge(_)) => ClassObjectKind::Edge,
            Self::Topology(EntityRef::Vertex(_)) => ClassObjectKind::Vertex,
            Self::Topology(EntityRef::Edgeuse(_)) => ClassObjectKind::Edgeuse,
            Self::Topology(EntityRef::Vertexuse(_)) => ClassObjectKind::Vertexuse,
            Self::Topology(EntityRef::Loop(_)) => ClassObjectKind::Loop,
            _ => ClassObjectKind::Other,
        }
    }
}

struct Geometry<'a> {
    body: &'a Brep,
    source: Curve,
}

impl ClassGeometry<Handle> for Geometry<'_> {
    fn curve(&self, handle: Handle) -> Option<&Curve> {
        match handle {
            Handle::Source => Some(&self.source),
            Handle::EdgeCurve(id) => edge::curve(self.body, id).ok().flatten(),
            Handle::Trim(id) => edgeuse::p1::uv_trim_curve(self.body, id).ok()?.0,
            _ => None,
        }
    }

    fn surface(&self, handle: Handle) -> Option<&Surface> {
        match handle {
            Handle::Surface(id) => face::p2::surface(self.body, id).ok().flatten(),
            _ => None,
        }
    }

    fn volume(&self, _: Handle) -> Option<&Volume> { None }
    fn point(&self, _: Handle) -> Option<Point3> { None }

    fn topology_entity(&self, handle: Handle) -> Option<(&Brep, EntityRef)> {
        match handle {
            Handle::Topology(id) => Some((self.body, id)),
            _ => None,
        }
    }

    fn topology_handle(&self, id: EntityRef) -> Option<Handle> { Some(Handle::Topology(id)) }

    fn classification_vertex_point(&self, handle: Handle) -> Option<Point3> {
        match handle {
            Handle::Topology(EntityRef::Vertex(id)) => Some(self.body.vertex(id).ok()?.point),
            _ => None,
        }
    }
}

impl CurveOnClassifyObjects<Handle> for Geometry<'_> {
    fn face(&self, id: FaceId) -> Handle { Handle::Topology(EntityRef::Face(id)) }
    fn vertex(&self, id: VertexId) -> Handle { Handle::Topology(EntityRef::Vertex(id)) }
    fn edge(&self, id: EdgeId) -> Handle { Handle::Topology(EntityRef::Edge(id)) }
    fn vertexuse(&self, id: VertexuseId) -> Handle { Handle::Topology(EntityRef::Vertexuse(id)) }
    fn edgeuse(&self, id: EdgeuseId) -> Handle { Handle::Topology(EntityRef::Edgeuse(id)) }
    fn edge_curve(&self, id: EdgeId) -> Handle { Handle::EdgeCurve(id) }
    fn trim_curve(&self, id: EdgeuseId) -> Handle { Handle::Trim(id) }
    fn face_surface(&self, id: FaceId) -> Option<Handle> { Some(Handle::Surface(id)) }
    fn loop_id(&self, handle: Handle) -> Option<LoopId> {
        match handle {
            Handle::Topology(EntityRef::Loop(id)) => Some(id),
            _ => None,
        }
    }
}

pub(super) fn run() {
    let mut k = Kernel::default();
    classify_uv_curves(&mut k, class);
    curve_lies_on_box_faces(&mut k);
    curve_lies_on_bowl_face(&mut k, class);
    trim_spatial_curves_on_bowl_face(&mut k);
    extract_face_boundary_curves(&mut k);
    edge_use_binormals::capture(&mut k);
    face_pair_discovery(&mut k);
    lamina_boundaries(&mut k);
    split_boundary_edge(&mut k);
    imprint_face_section(&mut k);
    imprint_open_sections(&mut k);
    closed_sections::capture(&mut k);
    inner_sections::capture(&mut k);
    spatial_orientation::capture(&mut k);
    periodic_seams::capture(&mut k);
}

pub(super) fn run_typed_classes() {
    let mut k = Kernel::default();
    let code = |location: PointClassType| f64::from(location.code());
    classify_uv_curves(&mut k, code);
    curve_lies_on_bowl_face(&mut k, code);
}

fn classify_uv_curves(k: &mut Kernel, class: fn(PointClassType) -> f64) {
    let (body, face, _, _) = fixture::holed_bowl(k).unwrap();
    for (name, points, knots, degree) in [
        ("crossing", &[(0., 0.75), (1., 0.25)][..], &[0., 0., 1., 1.][..], 1),
        ("along", &[(0., 0.4), (1., 0.4)], &[0., 0., 1., 1.], 1),
        ("reversed", &[(1., 0.4), (0., 0.4)], &[-2., -2., 3., 3.], 1),
        ("hole", &[(0.45, 0.5), (0.55, 0.5)], &[0., 0., 1., 1.], 1),
        ("vertex-touch", &[(0.02, 0.12), (0.08, 0.08), (0.14, 0.04)], &[2., 2., 5., 8., 8.], 1),
        ("interior-graze", &[(0.44, 0.36), (0.5, 0.44), (0.56, 0.36)], &[0., 0., 0., 1., 1., 1.], 2),
    ] {
        let controls = points.iter().map(|&(u, v)| CPoint::new(u, v, 0., NOW)).collect();
        let net = crv_basic::Curve::new(controls, degree, knots.to_vec()).unwrap();
        let source = Curve::from(BSplineCurve::from_nurb(net, 2, false));
        let domain = source.natural_interval();
        let geometry = Geometry { body: &body, source };
        let mut cc = CurveClassification::with_curve_interval(k, Handle::Source, domain, 1e-6);
        curve_on_classify(k, &body, face, &geometry, true, &mut cc, false, false, true)
            .unwrap_or_else(|error| panic!("{name}: {error:?}"));
        let mut row = vec![cc.size() as f64];
        for i in 0..cc.size() {
            let part = cc.at(i).unwrap();
            let range = part.interval();
            row.extend([range.min(), range.max(), class(part.start.point_class()), class(part.mid.point_class()),
                class(part.end.point_class())]);
        }
        super::row(&format!("face-curve-classification-{name}"), row);
    }
}

fn curve_lies_on_box_faces(k: &mut Kernel) {
    use solidcore::{curve::line::Line, primitive::api_primitives::create_box, topology::face::curve_on::curve_lies_on_face};
    let mut body = create_box(k, Point3::ZERO, 10., 20., 30.).unwrap();
    let faces = body.face_list().to_vec();
    for (name, start, end, tolerance) in [
        ("top", [2., 3., 30.], [8., 15., 30.], 1e-6),
        ("side", [0., 5., 10.], [0., 15., 20.], 1e-6),
        ("inside", [2., 3., 29.], [8., 15., 29.], 1e-6),
        ("above", [2., 3., 31.], [8., 15., 31.], 1e-6),
        ("past-trim", [-5., 3., 30.], [8., 15., 30.], 1e-6),
        ("tilted", [2., 3., 29.], [8., 15., 30.], 1e-6),
        ("near-steep", [5., 5., 30.], [5.005, 5., 29.9995], 1e-3),
        ("shared-edge", [2., 0., 30.], [8., 0., 30.], 1e-6),
    ] {
        let [x, y, z] = start;
        let [u, v, w] = end;
        let curve = Curve::from(Line::create_line_segment(3, Point3::new(x, y, z), Point3::new(u, v, w), None).unwrap());
        let interval = curve.natural_interval();
        let count = faces.iter().filter(|&&face| curve_lies_on_face(k, &mut body, face, &curve, interval, tolerance).unwrap()).count();
        super::row(&format!("curve-lies-on-face-{name}"), [count as f64]);
    }
}

fn curve_lies_on_bowl_face(k: &mut Kernel, class: fn(PointClassType) -> f64) {
    use solidcore::{geom::extent1d::Extent1d, topology::face::curve_on::curve_lies_on_face};
    let (mut body, face, _, _) = fixture::holed_bowl(k).unwrap();
    for (name, start, end, partial) in [
        ("curved-interior", (0.16, 0.18), (0.65, 0.31), false),
        ("curved-crossing", (0.2, 0.5), (0.8, 0.5), false),
        ("curved-subinterval", (0.2, 0.5), (0.8, 0.5), true),
        ("curved-hole", (0.45, 0.48), (0.55, 0.55), false),
        ("curved-hole-edge", (0.42, 0.4), (0.58, 0.4), false),
        ("curved-past-trim", (0.04, 0.2), (0.33, 0.27), false),
    ] {
        let (curve, _) = fixture::pair(start, end).unwrap();
        let mut range = curve.natural_interval();
        if partial {
            range = Extent1d::from_min_max(range.min(), range.evaluate(0.25));
        }
        let found = curve_lies_on_face(k, &mut body, face, &curve, range, 1e-6)
            .unwrap_or_else(|error| panic!("{name}: {error:?}"));
        super::row(&format!("curve-lies-on-face-{name}"), [u8::from(found) as f64]);
        if matches!(name, "curved-crossing" | "curved-subinterval") {
            let geometry = Geometry { body: &body, source: curve };
            let mut classes = CurveClassification::with_curve_interval(k, Handle::Source, range, 1e-6);
            curve_on_classify(k, &body, face, &geometry, true, &mut classes, false, false, true)
                .unwrap_or_else(|error| panic!("intervals for {name}: {error:?}"));
            let values = classes.intervals().iter().flat_map(|part| {
                let interval = part.interval();
                [interval.min(), interval.max(), class(part.mid.point_class())]
            });
            super::row(&format!("face-spatial-curve-intervals-{name}"), values);
        }
    }
    let (mut rational, rational_face, _, _) = fixture::bowl_with_warp(k, [0.08, 0.08, 0.92, 0.92], true, true, true).unwrap();
    let (curve, _) = fixture::pair((0.16, 0.18), (0.65, 0.31)).unwrap();
    let found = curve_lies_on_face(k, &mut rational, rational_face, &curve, curve.natural_interval(), 1e-6).unwrap();
    super::row("curve-lies-on-face-curved-rational-chart", [u8::from(found) as f64]);
}

fn trim_spatial_curves_on_bowl_face(k: &mut Kernel) {
    use solidcore::{curve::line::Line, topology::face::p2::create_curves_by_trimming};
    let (mut body, face, _, _) = fixture::holed_bowl(k).unwrap();
    let pair = |a, b| fixture::pair(a, b).unwrap().0;
    let controls = [(0.16, 0.22, 0.16 * 0.16 + 0.22 * 0.22),
        (0.405, 0.255, 0.16 * 0.65 + 0.22 * 0.29), (0.65, 0.29, 0.65 * 0.65 + 0.29 * 0.29),
        (0.665, 0.295, 0.61), (0.68, 0.3, 0.73)];
    let net = crv_basic::Curve::new(controls.into_iter().map(|(x, y, z)| CPoint::new(x, y, z, NOW)).collect(),
        2, vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.]).unwrap();
    let mixed = Curve::from(BSplineCurve::from_nurb(net, 3, false));
    let transverse = Curve::from(Line::from_points(Point3::new(0.2, 0.2, -0.4), Point3::new(0.2, 0.2, 1.0), 3));
    for (name, curve) in [
        ("crossing", pair((0.2, 0.5), (0.8, 0.5))),
        ("outer-enter", pair((0.02, 0.2), (0.5, 0.2))),
        ("hole", pair((0.45, 0.48), (0.55, 0.55))),
        ("hole-edge", pair((0.42, 0.4), (0.58, 0.4))),
        ("mixed", mixed), ("transverse", transverse),
    ] {
        let result = create_curves_by_trimming(k, &mut body, face, Some(1e-6), Some(&[Some(curve)]), None, true, false)
            .unwrap_or_else(|error| panic!("spatial trim {name}: {error:?}"));
        let parts = result.curves_3d.unwrap();
        super::row(&format!("face-spatial-trim-{name}"), parts.iter().flat_map(|part| {
            let range = part.natural_interval();
            let sample = part.evaluate_point(k, range.evaluate(0.5)).unwrap();
            [range.min(), range.max(), sample.x, sample.y, sample.z]
        }));
    }
}

fn extract_face_boundary_curves(k: &mut Kernel) {
    use solidcore::{nurbs::b_spline_surface_n_lib::p2::OrientType, primitive::api_primitives::create_sphere,
        topology::{brep::{p2::ArenaNotifyState, p9::make_vertex_loop}, face::p2::create_curves_from_face}};
    let (mut bowl, face, _, _) = fixture::holed_bowl(k).unwrap();
    let mut state = ArenaNotifyState::new(&bowl);
    make_vertex_loop(&mut bowl, face, Point3::new(0.2, 0.25, 0.1025), OrientType::Opposite, &mut state.env(None)).unwrap();
    for (name, orientation) in [("bowl-forward", OrientType::Same), ("bowl-reversed", OrientType::Opposite)] {
        let curves = create_curves_from_face(k, &mut bowl, face, orientation, true, true).unwrap();
        emit_face_boundary(k, name, curves);
    }
    let use_ = face::p2::upward_faceuse(&bowl, face).unwrap().unwrap();
    let loops = edgeuse::p1::faceuse_loopuses(&bowl, use_, false, None).unwrap();
    let missing = edgeuse::p1::loopuse_edgeuses(&bowl, loops[0]).unwrap()[0];
    edgeuse::p1::delete_uv_trim_curve(&mut bowl, missing).unwrap();
    assert!(edgeuse::p1::uv_trim_curve(&bowl, missing).unwrap().0.is_none());
    let recovered = create_curves_from_face(k, &mut bowl, face, OrientType::Same, true, true).unwrap();
    assert!(edgeuse::p1::uv_trim_curve(&bowl, missing).unwrap().0.is_some());
    emit_face_boundary(k, "bowl-recovered", recovered);
    let mut sphere = create_sphere(k, Point3::ZERO, 2.).unwrap();
    let face = sphere.face_list()[0];
    for (name, spatial, uv) in [("sphere-paired", true, true), ("sphere-uv", false, true)] {
        let curves = create_curves_from_face(k, &mut sphere, face, OrientType::Same, spatial, uv).unwrap();
        emit_face_boundary(k, name, curves);
    }
}

fn emit_face_boundary(k: &Kernel, name: &str, boundary: solidcore::topology::face::p2::FaceCurves) {
    use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
    let mut row = vec![boundary.curve_loops.len() as f64, boundary.loop_points.len() as f64,
        boundary.filled_gaps.len() as f64, boundary.edges.len() as f64];
    let mut index = 0;
    let uv = boundary.uv_curves.unwrap();
    for count in boundary.curve_loops {
        let mut area = 0.;
        let mut chord_total = 0.;
        let mut gaps = 0.;
        for i in index..index + count as usize {
            let reversed = boundary.curve_orients[i] == OrientType::Opposite;
            let (a, b) = ends(k, &uv[i], reversed);
            area += (a.x * b.y - a.y * b.x) / 2.;
            if let Some(curves) = &boundary.curves_3d {
                let (first, last) = ends(k, &curves[i], reversed);
                chord_total += first.distance(last);
            }
            if boundary.filled_gaps.contains(&i) {
                gaps += a.distance(b);
            }
        }
        index += count as usize;
        row.extend([count as f64, area, chord_total, gaps]);
    }
    row.extend(boundary.loop_points.into_iter().flat_map(|p| [p.x, p.y, p.z]));
    super::row(&format!("face-boundary-curves-{name}"), row);

    fn ends(k: &Kernel, curve: &Curve, reverse: bool) -> (Point3, Point3) {
        let range = curve.natural_interval();
        let a = curve.evaluate_point(k, range.min()).unwrap();
        let b = curve.evaluate_point(k, range.max()).unwrap();
        if reverse { (b, a) } else { (a, b) }
    }
}

fn face_pair_discovery(k: &mut Kernel) {
    use solidcore_record::brep::Surface as SurfaceRecord;
    let mut plane = |origin, u_axis, v_axis, bounds| {
        let record = SurfaceRecord::Plane { origin, u_axis, v_axis };
        let eval = solidcore_convert::surface(&record).unwrap();
        let (support, domain) = solidcore::surface::from_parameters::from_parameters(k, &eval, bounds).unwrap();
        let mut shape = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
        face_on(k, &mut shape, support, &domain).unwrap();
        let face = shape.face_list()[0];
        (shape, face)
    };
    let x = [1., 0., 0.];
    let y = [0., 1., 0.];
    let z = [0., 0., 1.];
    let origin = [0.; 3];
    let cross_first = plane(origin, x, y, [[0., 4.], [-1., 1.]]);
    let cross_second = plane(origin, x, z, [[1., 3.], [-1., 1.]]);
    let coplanar_first = plane(origin, x, y, [[0., 2.], [0., 2.]]);
    let coplanar_second = plane(origin, x, y, [[1., 3.], [1., 3.]]);
    let slice = plane([0., 0.5, 0.], x, z, [[0., 1.], [-0.1, 2.]]);
    let point_first = plane(origin, x, y, [[0., 2.], [-1., 1.]]);
    let point_second = plane(origin, x, z, [[2., 4.], [-1., 1.]]);
    let (bowl, bowl_face, _, _) = fixture::holed_bowl(k).unwrap();
    let (first_remapped, first_face, _, _) = fixture::holed_bowl(k).unwrap();
    let (remapped, remapped_face, _, _) = fixture::bowl_in_chart(k, [0.2, 0.25, 0.8, 0.75], false, true).unwrap();
    let (hole, hole_face, _, _) = fixture::holed_bowl(k).unwrap();
    let (inside, inside_face, _, _) = fixture::bowl_in_chart(k, [0.45, 0.45, 0.55, 0.55], false, true).unwrap();
    let (first_projective, face_before_warp, _, _) = fixture::holed_bowl(k).unwrap();
    let (projective, projective_face, _, _) = fixture::bowl_with_warp(k, [0.2, 0.25, 0.8, 0.75], false, true, true).unwrap();
    for (name, (mut a, f), (mut b, g), coincident) in [
        ("transverse", cross_first, cross_second, false),
        ("coplanar", coplanar_first, coplanar_second, true),
        ("spline-hole", (bowl, bowl_face), slice, false),
        ("point", point_first, point_second, false),
        ("spline-remapped", (first_remapped, first_face), (remapped, remapped_face), true),
        ("spline-in-hole", (hole, hole_face), (inside, inside_face), true),
        ("spline-projective", (first_projective, face_before_warp), (projective, projective_face), true),
    ] {
        let result = face_intersect_breps(k, FaceBreps::Two(&mut a, &mut b), f, g, 1e-5, 1.,
            &FaceIntersectOptions { want_this_uv_curves: true, want_other_uv_curves: true, want_points: true,
                coincidence: Some(coincident), ..Default::default() }).unwrap_or_else(|error| panic!("{name}: {error:?}"));
        let points = result.points_3d.unwrap_or_default();
        let mut row = vec![result.curves_3d.len() as f64, points.len() as f64];
        for curve in &result.curves_3d {
            let range = curve.natural_interval();
            for t in [range.min(), range.max()] {
                let p = curve.evaluate_point(k, t).unwrap();
                row.extend([p.x, p.y, p.z]);
            }
        }
        row.extend(points.into_iter().flat_map(|p| [p.x, p.y, p.z]));
        super::row(&format!("face-pair-discovery-{name}"), row);
    }
}

fn lamina_boundaries(k: &mut Kernel) {
    use solidcore::{primitive::api_primitives::create_box, topology::{edgeuse::p1::edge_is_lamina,
        face::{p3::{has_consecutive_lamina_edges, is_lamina}, p4::edges}, topology_traverser::has_lamina_edge}};
    let (sheet, _, _, _) = fixture::holed_bowl(k).unwrap();
    let closed = create_box(k, solidcore::math::Point3::ZERO, 1., 2., 3.).unwrap();
    for (name, body) in [("holed-sheet", sheet), ("closed-box", closed)] {
        let mut row = [0.; 7];
        for &f in body.face_list() {
            row[0] += 1.;
            row[1] += edges(&body, f, None, false, None).unwrap().len() as f64;
            row[2] += edges(&body, f, None, true, None).unwrap().len() as f64;
            row[3] += u8::from(is_lamina(&body, f).unwrap()) as f64;
            row[4] += u8::from(has_lamina_edge(&body, f).unwrap()) as f64;
            row[5] += u8::from(has_consecutive_lamina_edges(&body, f).unwrap()) as f64;
        }
        row[6] = body.edge_list().iter().filter(|&&e| edge_is_lamina(&body, e).unwrap()).count() as f64;
        super::row(&format!("face-boundary-lamina-{name}"), row.to_vec());
    }
}

fn split_boundary_edge(k: &mut Kernel) {
    use solidcore::{primitive::api_primitives::create_box, topology::face::p4::edges as face_edges};
    let mut body = create_box(k, solidcore::math::Point3::ZERO, 4., 4., 4.).unwrap();
    body.set_editing_enabled(true);
    let edge = body.edge_list()[0];
    let domain = body.edge(edge).unwrap().interval;
    let span = domain.max() - domain.min();
    let first_parameter = domain.min() + 0.25 * span;
    let second_parameter = domain.min() + 0.75 * span;
    let first = split_edge_at(k, &mut body, edge, first_parameter);
    let [a, b] = first.edges.unwrap();
    let (lower, upper) = if body.edge(a).unwrap().interval.min() < body.edge(b).unwrap().interval.min() { (a, b) } else { (b, a) };
    let reuse = split_edge_at(k, &mut body, upper, first_parameter);
    let second = split_edge_at(k, &mut body, upper, second_parameter);
    let mut parts = vec![lower, second.edges.unwrap()[0], second.edges.unwrap()[1]];
    parts.sort_by(|&a, &b| body.edge(a).unwrap().interval.min().total_cmp(&body.edge(b).unwrap().interval.min()));
    let total_face_edges: usize = body.face_list().iter().map(|&f| face_edges(&body, f, None, false, None).unwrap().len()).sum();
    let mut row = vec![body.vertex_list().len() as f64, body.edge_list().len() as f64, total_face_edges as f64,
        u8::from(!reuse.split && reuse.vertex == first.vertex) as f64];
    for part in parts {
        let model = body.edge(part).unwrap();
        row.extend([(model.interval.min() - domain.min()) / span, (model.interval.max() - domain.min()) / span,
            model.edgeuses.len() as f64 / 2.]);
    }
    super::row("boundary-imprint-split-box-edge", row);
}

fn split_edge_at(k: &mut Kernel, body: &mut Brep, edge: solidcore::topology::EdgeId, parameter: f64)
    -> solidcore::topology::brep::p9::SplitEdgeOutput
{
    use solidcore::{error::EntityRef, geom::object::ObjectRef, topology::brep::{p3, p9}};
    p3::with_kernel_callbacks(k, body, |k, b, env| {
        let serial = b.notify_serial().unwrap();
        p9::make_vertex_split_edge(k, b, edge, parameter, env, &|id, kind| ObjectRef {
            key: p3::topology_ref(serial, EntityRef::Edge(id)).key,
            type_code: kind,
        })
    }).unwrap()
}

fn imprint_face_section(k: &mut Kernel) {
    use solidcore::{math::Vec3, nurbs::b_spline_surface_n_lib::p2::OrientType,
        primitive::api_curves::create_line_segment, topology::{brep::p5::{EdgeInFace, make_edge_in_face_with_uv_curve},
        face::p4::{edges, upward_loopuses}}};
    let plane = solidcore_record::brep::Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] };
    let eval = solidcore_convert::surface(&plane).unwrap();
    let (support, bounds) = solidcore::surface::from_parameters::from_parameters(k, &eval, [[0., 2.], [-1., 1.]]).unwrap();
    let mut sheet = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    face_on(k, &mut sheet, support, &bounds).unwrap();
    let sheet_face = sheet.face_list()[0];
    let line = Curve::from(create_line_segment(Vec3::ZERO, Vec3::new(2., 0., 0.)).unwrap());
    let (bowl, bowl_face, _, _) = fixture::holed_bowl(k).unwrap();
    let (parabola, pcurve) = fixture::pair((0.08, 0.25), (0.92, 0.25)).unwrap();
    for (name, mut body, face, curve, uv) in [("rectangle", sheet, sheet_face, line, None),
        ("holed-bowl", bowl, bowl_face, parabola, Some(pcurve))]
    {
        body.set_editing_enabled(true);
        let interval = curve.natural_interval();
        let start = curve.evaluate_point(k, interval.min()).unwrap();
        let end = curve.evaluate_point(k, interval.max()).unwrap();
        let a = split_at_xy(k, &mut body, start);
        let b = split_at_xy(k, &mut body, end);
        let mut made = EdgeInFace::default();
        make_edge_in_face_with_uv_curve(k, &mut body, true, Some(face), Some(a), Some(b), curve, uv,
            interval, OrientType::Same, 1e-5, &mut made, None).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        let section = body.edge(made.edge.unwrap()).unwrap();
        let mut regions: Vec<_> = body.face_list().iter().map(|&f| (
            upward_loopuses(&body, f, false, None).unwrap().len(), edges(&body, f, None, false, None).unwrap().len())).collect();
        regions.sort_unstable();
        let mut row = vec![body.face_list().len() as f64, body.vertex_list().len() as f64,
            body.edge_list().len() as f64, section.edgeuses.len() as f64 / 2.];
        for (loops, edges) in regions {
            row.extend([loops as f64, edges as f64]);
        }
        super::row(&format!("face-section-imprint-{name}"), row);
    }
}

fn split_at_xy(k: &mut Kernel, body: &mut Brep, point: Point3) -> VertexId {
    let (id, t) = body.edge_list().iter().find_map(|&id| {
        let edge = body.edge(id).unwrap();
        let curve = edge.curve.as_ref().unwrap();
        let low = edge.interval.min();
        let high = edge.interval.max();
        let a = curve.evaluate_point(k, low).unwrap();
        let b = curve.evaluate_point(k, high).unwrap();
        let direction = Point3::new(b.x - a.x, b.y - a.y, 0.);
        let fraction = Point3::new(point.x - a.x, point.y - a.y, 0.).dot(direction) / direction.dot(direction);
        if !(0. < fraction && fraction < 1.) {
            return None;
        }
        let t = low + fraction * (high - low);
        (point.distance(curve.evaluate_point(k, t).unwrap()) < 1e-10).then_some((id, t))
    }).unwrap_or_else(|| panic!("no boundary edge for {point:?}"));
    split_edge_at(k, body, id, t).vertex.unwrap()
}

fn imprint_open_sections(k: &mut Kernel) {
    use solidcore::{geom::object::ObjectRef, intersect::point_class::{BrepMerge, PointClassification},
        nurbs::b_spline_surface_n_lib::p2::OrientType, primitive::api_curves::create_line_segment,
        topology::{brep::{p3, p5::{EdgeInFace, make_edge_in_face_with_uv_curve}}, face::p4::{edges, upward_loopuses}}};

    for (name, last_x) in [("boundary-strut", 2.), ("interior-strut", 1.5)] {
        let plane = solidcore_record::brep::Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] };
        let eval = solidcore_convert::surface(&plane).unwrap();
        let (support, bounds) = solidcore::surface::from_parameters::from_parameters(k, &eval, [[0., 2.], [-1., 1.]]).unwrap();
        let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
        face_on(k, &mut body, support, &bounds).unwrap();
        body.set_editing_enabled(true);
        let face = body.face_list()[0];
        let a = Point3::new(0.5, 0., 0.);
        let b = Point3::new(last_x, 0., 0.);
        let start = merge_face_point(k, &mut body, face, a);
        if last_x == 2. {
            let loops = upward_loopuses(&body, face, false, None).unwrap();
            super::row("face-section-imprint-isolated-vertex", vec![body.face_list().len() as f64,
                body.vertex_list().len() as f64, body.edge_list().len() as f64, loops.len() as f64]);
        }
        let end = if last_x == 2. { split_at_xy(k, &mut body, b) } else { merge_face_point(k, &mut body, face, b) };
        let curve = Curve::from(create_line_segment(a, b).unwrap());
        let (edge, _) = insert(k, &mut body, face, start, end, curve, None);
        record(name, &body, &[edge]);
    }

    let (mut bowl, face, _, _) = fixture::holed_bowl(k).unwrap();
    bowl.set_editing_enabled(true);
    let (first, first_uv) = fixture::pair((0.08, 0.5), (0.42, 0.5)).unwrap();
    let (second, second_uv) = fixture::pair((0.58, 0.5), (0.92, 0.5)).unwrap();
    let t = first.natural_interval();
    let a = split_at_xy(k, &mut bowl, first.evaluate_point(k, t.min()).unwrap());
    let b = split_at_xy(k, &mut bowl, first.evaluate_point(k, t.max()).unwrap());
    let t = second.natural_interval();
    let c = split_at_xy(k, &mut bowl, second.evaluate_point(k, t.min()).unwrap());
    let d = split_at_xy(k, &mut bowl, second.evaluate_point(k, t.max()).unwrap());
    let (first_edge, first_face) = insert(k, &mut bowl, face, a, b, first, Some(first_uv));
    assert!(first_face.is_none());
    record("hole-bridge", &bowl, &[first_edge]);
    let (second_edge, second_face) = insert(k, &mut bowl, face, c, d, second, Some(second_uv));
    assert!(second_face.is_some());
    record("hole-bridge-pair", &bowl, &[first_edge, second_edge]);

    fn merge_face_point(k: &mut Kernel, body: &mut Brep, face: FaceId, point: Point3) -> VertexId {
        let target = EntityRef::Face(face);
        let mut classification = PointClassification::new(1e-5);
        classification.set_class_object(PointClassType::Face, Some(Handle::Topology(target)));
        let output = p3::with_kernel_callbacks(k, body, |k, b, env| {
            let serial = b.notify_serial().unwrap();
            classification.merge_into_brep(k, point, BrepMerge { brep: b, target, handle: &Handle::Topology,
                notifications: env, curve_ref: &|id, kind| ObjectRef { key: p3::topology_ref(serial, EntityRef::Edge(id)).key, type_code: kind } })
        }).unwrap();
        assert_eq!(classification.point_class(), PointClassType::Vertex);
        match output.new_vertices.as_slice() {
            [Handle::Topology(EntityRef::Vertex(v))] => *v,
            _ => panic!("expected one imprinted face vertex"),
        }
    }

    fn insert(k: &mut Kernel, b: &mut Brep, face: FaceId, start: VertexId, end: VertexId, curve: Curve, uv: Option<Curve>)
        -> (EdgeId, Option<FaceId>)
    {
        let interval = curve.natural_interval();
        let mut made = EdgeInFace::default();
        make_edge_in_face_with_uv_curve(k, b, true, Some(face), Some(start), Some(end), curve, uv,
            interval, OrientType::Same, 1e-5, &mut made, None).unwrap();
        (made.edge.unwrap(), made.face)
    }

    fn record(name: &str, body: &Brep, sections: &[EdgeId]) {
        let mut regions: Vec<_> = body.face_list().iter().map(|&f| (
            upward_loopuses(body, f, false, None).unwrap().len(), edges(body, f, None, false, None).unwrap().len())).collect();
        regions.sort_unstable();
        let mut row = vec![body.face_list().len() as f64, body.vertex_list().len() as f64, body.edge_list().len() as f64];
        for (loops, edges) in regions {
            row.extend([loops as f64, edges as f64]);
        }
        for &edge in sections {
            row.push(body.edge(edge).unwrap().edgeuses.len() as f64 / 2.);
        }
        super::row(&format!("face-section-imprint-{name}"), row);
    }
}

fn class(location: PointClassType) -> f64 {
    match location {
        PointClassType::Nothing | PointClassType::Region => 0.,
        PointClassType::Face => 1.,
        PointClassType::Edge => 2.,
        PointClassType::Vertex => 3.,
        _ => -1.,
    }
}
