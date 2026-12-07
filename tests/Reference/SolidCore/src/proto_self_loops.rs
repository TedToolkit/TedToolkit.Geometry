use solidcore::{
    Brep, EdgeId, EntityRef, FaceId, Kernel, Point2, Point3, Result, SolidError, Vec3,
    curve::{curve::{Curve, p8::CurveIntersectOptions}, line::Line},
    geom::{attribute::ObjectKey, extent1d::Extent1d, extent2d::Extent2d, solution_array::SolutionType, tol::USE_DEFAULT},
    intersect::{curve_class::{CurveClassification, CurveInterval},
        point_class::{ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification}},
    nurbs::b_spline_surface_n_lib::p2::OrientType,
    surface::{surface::{Surface, p4::NoObject}, volume::Volume},
    topology::{brep::{p3::new_brep, p5::create_wire_edge_from_curve, sheet::face_on}, edge, face,
        proto_topology::{ProtoBrep, ProtoEdgeId, ProtoGeometry, ProtoTopologyManager, ProtoVertexId,
            EdgeDefinition, VertexDefinition, p1::ProtoTopology}},
};
use solidcore_record::brep::{Curve as CurveRecord, Surface as SurfaceRecord};

#[derive(Clone, Copy, PartialEq)]
struct Handle(usize, ClassObjectKind);

impl ClassObject for Handle {
    fn class_kind(&self) -> ClassObjectKind { self.1 }
}

#[derive(Default)]
struct Geometry {
    curves: Vec<Curve>,
    edge_faces: Vec<(usize, usize)>,
    split_points: Vec<Point3>,
    crossing: Option<EdgeFaceInput>,
    pair: Vec<SourceFace>,
}

struct SourceFace { body: Brep, face: FaceId, domain: Extent2d }

struct EdgeFaceInput {
    wire: Brep,
    edge: EdgeId,
    sheet: Brep,
    face: FaceId,
    domain: Extent2d,
    edge_zone: f64,
}

impl ClassGeometry<Handle> for Geometry {
    fn curve(&self, handle: Handle) -> Option<&Curve> {
        self.curves.get(handle.0).or_else(|| {
            let input = self.crossing.as_ref()?;
            edge::curve(&input.wire, input.edge).ok().flatten()
        })
    }
    fn surface(&self, handle: Handle) -> Option<&Surface> {
        if let Some(input) = self.pair.get(handle.0) {
            return face::p2::surface(&input.body, input.face).ok().flatten();
        }
        let input = self.crossing.as_ref()?;
        face::p2::surface(&input.sheet, input.face).ok().flatten()
    }
    fn volume(&self, _: Handle) -> Option<&Volume> { None }
    fn point(&self, _: Handle) -> Option<Point3> { Some(Point3::ZERO) }
    fn classification_vertex_point(&self, handle: Handle) -> Option<Point3> {
        if handle.0 == 0 { Some(Point3::ZERO) } else { self.split_points.get(handle.0 - 1).copied() }
    }
    fn topology_entity(&self, handle: Handle) -> Option<(&Brep, EntityRef)> {
        if handle.1 == ClassObjectKind::Face {
            if let Some(input) = self.pair.get(handle.0) {
                return Some((&input.body, EntityRef::Face(input.face)));
            }
        }
        let input = self.crossing.as_ref()?;
        match handle.1 {
            ClassObjectKind::Edge => Some((&input.wire, EntityRef::Edge(input.edge))),
            ClassObjectKind::Face => Some((&input.sheet, EntityRef::Face(input.face))),
            _ => None,
        }
    }
    fn topology_zone_tol_3d(&self, handle: Handle) -> Option<f64> {
        if handle.1 == ClassObjectKind::Face && self.pair.get(handle.0).is_some() { return Some(1e-5); }
        let input = self.crossing.as_ref()?;
        match handle.1 {
            ClassObjectKind::Edge => Some(input.edge_zone),
            ClassObjectKind::Face => Some(1e-5),
            _ => None,
        }
    }
}

impl ProtoGeometry<Handle> for Geometry {
    fn curve_mut(&mut self, handle: Handle) -> Option<&mut Curve> { self.curves.get_mut(handle.0) }
}

impl ProtoTopology<Handle> for Geometry {
    fn vertex_use_faces(&self, _: Handle) -> Result<Vec<Option<Handle>>> { Ok(Vec::new()) }
    fn edge_use_faces(&self, handle: Handle) -> Result<Vec<Option<Handle>>> {
        Ok(self.edge_faces.iter().filter(|&&(edge, _)| edge == handle.0)
            .map(|&(_, face)| Some(Handle(face, ClassObjectKind::Face))).collect())
    }
    fn edge_start_vertex(&self, _: Handle) -> Result<Option<Handle>> { Ok(None) }
    fn edge_other_vertex(&self, _: Handle, _: Option<Handle>) -> Result<Option<Handle>> { Ok(None) }
    fn vertex_point(&self, _: Handle) -> Result<Point3> { Ok(Point3::ZERO) }
    fn edge_brep(&self, _: Handle) -> Result<Option<ObjectKey>> { Ok(None) }
    fn edge_faces(&self, _: Handle) -> Result<Vec<Handle>> { Ok(Vec::new()) }
}

impl ProtoBrep<Handle> for Geometry {
    fn edge_interval(&self, _: Handle) -> Option<Extent1d> {
        let input = self.crossing.as_ref()?;
        edge::interval(&input.wire, input.edge).ok()
    }
    fn edge_curve(&self, _: Handle) -> Option<Option<Handle>> {
        self.crossing.as_ref().map(|_| Some(Handle(0, ClassObjectKind::Curve)))
    }
    fn topology_tolerance(&self, handle: Handle) -> Option<f64> {
        self.topology_zone_tol_3d(handle).or(Some(0.))
    }
    fn face_uv_domain(&self, handle: Handle) -> Option<Extent2d> {
        self.pair.get(handle.0).map(|input| input.domain).or_else(|| self.crossing.as_ref().map(|input| input.domain))
    }
    fn face_trim_uv_domain(&mut self, _: &Kernel, _: Handle) -> Result<Extent2d> { Err(unavailable()) }
    fn face_point_classify_uv(&mut self, _: &Kernel, _: Handle, _: Point2, _: f64) -> Result<PointClassType> {
        Err(unavailable())
    }
    fn set_face_uv_domain(&mut self, _: Handle, _: Extent2d) -> Option<()> { None }
    fn face_surface(&self, handle: Handle) -> Option<Option<Handle>> {
        if self.pair.get(handle.0).is_some() { return Some(Some(Handle(handle.0, ClassObjectKind::Surface))); }
        self.crossing.as_ref().map(|_| Some(Handle(0, ClassObjectKind::Surface)))
    }
    fn edge_edgeuse_of_face(&self, _: Handle, _: Handle) -> Result<Option<Handle>> { Ok(None) }
    fn edge_is_connected_to_face(&self, _: Handle, _: Handle) -> Result<bool> { Ok(false) }
    fn vertex_common_edges(&self, _: Handle, _: Handle) -> Result<Vec<Handle>> { Ok(Vec::new()) }
    fn brep_squeeze_edge(&mut self, _: &mut Kernel, _: Handle, _: Handle, _: Handle) -> Result<()> { Err(unavailable()) }
    fn face_curve_on_classify(&self, _: &Kernel, _: Handle, _: bool, _: &mut CurveClassification<Handle>) -> Result<bool> {
        Err(unavailable())
    }
    fn edgeuse_evaluate_binormal(&mut self, _: &Kernel, _: Handle, _: f64) -> Result<Vec3> { Err(unavailable()) }
    fn brep_make_edge_in_face(&mut self, _: &Kernel, _: Handle, _: Handle, _: Handle, _: Handle,
        _: Curve, _: Option<Curve>, _: Extent1d, _: OrientType, _: f64) -> Result<(Option<Handle>, Option<Handle>, Option<Handle>)> {
        Err(unavailable())
    }
    fn brep_point_3d_classify(&mut self, _: &Kernel, _: Handle, point: Point3, tolerance: f64, _: bool) -> Result<PointClassification<Handle>> {
        self.split_points.push(point);
        let mut classification = PointClassification::new(tolerance);
        classification.set_class_object(PointClassType::Vertex, Some(Handle(self.split_points.len(), ClassObjectKind::Vertex)));
        Ok(classification)
    }
    fn insert_curve(&mut self, curve: Curve) -> Option<Handle> {
        let handle = Handle(self.curves.len(), ClassObjectKind::Curve);
        self.curves.push(curve);
        Some(handle)
    }
}

fn unavailable() -> SolidError { SolidError::invalid_input("proto self-loop probe", "no owning face or edge") }

pub(super) fn run() {
    let k = Kernel::default();
    for (name, end, tolerance) in [
        ("long-absorbed", 5e-5, 1e-4), ("long-split", 5e-4, 1e-4),
        ("short-absorbed", 1e-6, 1e-4), ("short-discarded", 1e-6, 1e-7),
    ] {
        let (mut m, mut geometry, vertex) = setup(&k, tolerance, false);
        resolve(name, &k, &mut m, &mut geometry, vertex, line([0.; 3], [end, 0., 0.]));
    }
    for (name, curve) in [("fixed-line", line([0.; 3], [5e-5, 0., 0.])), ("fixed-bulge", bulge(&k))] {
        let (mut m, mut geometry, vertex) = setup(&k, 1e-5, true);
        resolve(name, &k, &mut m, &mut geometry, vertex, curve);
    }
    for (name, shift, length) in [
        ("moved-absorption", 2e-4, 1e-3), ("new-overlap", 5e-3, 1e-3), ("existing-overlap", 1.01e-4, 5e-5),
    ] {
        let (mut m, mut geometry, vertex) = setup(&k, 1e-4, false);
        let first = append(&k, &mut m, &mut geometry, vertex, line([0.; 3], [5e-5, 0., 0.]));
        assert_eq!(m.resolve_proto_edge(&k, &mut geometry, first).unwrap().len(), 1);
        resolve(name, &k, &mut m, &mut geometry, vertex, line([shift, 0., 0.], [shift, length, 0.]));
    }
    edge_lookup_and_transfer(&k);
    definition_choice(&k);
    edge_splits(&k);
    crossing_edge_splits(&k);
    overlapping_edge_splits(&k);
    multiple_edge_contacts(&k);
    edge_face_crossings(&mut Kernel::default());
    relate_face_intervals(&mut Kernel::default());
}

fn relate_face_intervals(k: &mut Kernel) {
    let h = Handle(0, ClassObjectKind::Other);
    for (name, coincident, short) in [("transverse", false, false), ("coincident", true, false), ("touch", false, true)] {
        let first = source_plane(k, false, true, [[0., if short { 2. } else { 4. }], [if coincident { 0. } else { -1. }, 1.]]);
        let second = source_plane(k, true, coincident, [[if short { 0. } else { 1. }, if short { 2. } else { 3. }],
            [-1., if coincident { 0. } else { 1. }]]);
        let spatial = line([0.; 3], [4., 0., 0.]);
        let domain = spatial.natural_interval();
        let uv = |a, b| Curve::from(Line::create_line_segment(2, Vec3::new(a, 0., 0.), Vec3::new(b, 0., 0.), None).unwrap());
        let mut geometry = Geometry { curves: vec![spatial, uv(0., 4.), uv(4., 0.)], pair: vec![first, second], ..Geometry::default() };
        let mut m = ProtoTopologyManager::new(k, (h, &geometry.pair[0].body), (h, &geometry.pair[1].body), h, 1e-5, 0.01, -1.).unwrap();
        let faces = [Handle(0, ClassObjectKind::Face), Handle(1, ClassObjectKind::Face)];
        let pc = |side: usize, x: f64| {
            let mut p = PointClassification::new(1e-5);
            p.set_class_object(PointClassType::Face, Some(faces[side]));
            p.set_uv_param(Point2::new(if side == 0 { x } else { 4. - x }, 0.));
            p
        };
        if short {
            m.find_or_create_proto_vertex_pcs(k, &geometry, &mut pc(0, 2.), &mut pc(1, 2.)).unwrap();
            let pv = m.proto_vertex(m.proto_vertices()[0]).unwrap();
            super::row("proto-face-pair-touch", [m.proto_edges().len() as f64, m.proto_vertices().len() as f64, pv.position().x]);
            continue;
        }
        let chart = |x| domain.min() + x / 4. * (domain.max() - domain.min());
        let range = Extent1d::from_min_max(chart(1.), chart(3.));
        let classifications = [0, 1].map(|side| {
            let mut cc = CurveClassification::with_curve_interval(k, Handle(0, ClassObjectKind::Curve), domain, 1e-5);
            cc.set_face(Some(faces[side]));
            cc.set_uv_curve1(Some(Handle(side + 1, ClassObjectKind::Curve)));
            cc
        });
        let mut observe = || {
            let [mut a, mut b] = [0, 1].map(|side| {
                let mut part = CurveInterval::with_interval(k, &range, Some(&classifications[side]));
                part.start = pc(side, 1.);
                part.mid = pc(side, 2.);
                part.end = pc(side, 3.);
                part
            });
            m.find_or_create_proto_edge(k, &mut geometry, 1e-5, &classifications[0], &mut a, &classifications[1], &mut b)
                .unwrap()
        };
        let (id, created) = observe();
        let (again, created_twice) = observe();
        let id = id.unwrap();
        if coincident {
            let pf = m.create_proto_face(Some(faces[0]), Some(faces[1]), &[id]).unwrap();
            m.relate_coincident_pf(id, pf).unwrap();
        }
        let e = m.proto_edge(id).unwrap();
        let definition = m.edge_def(e.edge_definitions()[0]).unwrap();
        let midpoint = |which| geometry.curve(definition.xsect_uv_curve(which).unwrap()).unwrap()
            .evaluate_point(k, chart(2.)).unwrap().x;
        super::row(&format!("proto-face-pair-{name}"), [
            m.proto_edges().len() as f64, m.proto_vertices().len() as f64, flag(created),
            flag(again == Some(id) && !created_twice), e.num_edge_definitions() as f64,
            m.proto_vertex(e.start_proto_vertex().unwrap()).unwrap().position().x,
            m.proto_vertex(e.end_proto_vertex().unwrap()).unwrap().position().x,
            midpoint(1), midpoint(2), e.coinc_proto_faces().len() as f64,
        ]);
    }
}

fn source_plane(k: &mut Kernel, reversed_u: bool, horizontal: bool, bounds: [[f64; 2]; 2]) -> SourceFace {
    let u_axis = if reversed_u { [-1., 0., 0.] } else { [1., 0., 0.] };
    let v_axis = if horizontal { [0., 1., 0.] } else { [0., 0., 1.] };
    let origin = if reversed_u { [4., 0., 0.] } else { [0.; 3] };
    let plane = solidcore_convert::surface(&SurfaceRecord::Plane { origin, u_axis, v_axis }).unwrap();
    let (surface, domain) = solidcore::surface::from_parameters::from_parameters(k, &plane, bounds).unwrap();
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    face_on(k, &mut body, surface, &domain).unwrap();
    let face = body.face_list()[0];
    SourceFace { body, face, domain }
}

fn edge_face_crossings(k: &mut Kernel) {
    let handle = Handle(0, ClassObjectKind::Other);
    for (name, slope, bows, swap, edge_zone) in [
        ("transverse", 0.05, false, false, 0.006), ("swapped", 0.05, false, true, 0.006),
        ("tangent", 0.01, false, false, 0.006), ("bulge", 0., true, false, 0.006),
    ] {
        let curve = if bows {
            let input = solidcore_convert::curve(&CurveRecord::Spline { knots: vec![0., 0., 0., 1., 1., 1.],
                points: vec![[0., 0., 0.], [0.5, 0., 0.04], [1., 0., 0.]] }).unwrap();
            solidcore::curve::from_parameters::from_parameters(k, &input, [0., 1.]).unwrap().curve
        } else {
            line([0., 0., -0.5 * slope], [1., 0., 0.5 * slope])
        };
        let interval = curve.natural_interval();
        let mut wire = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
        let edge = create_wire_edge_from_curve(k, &mut wire, curve, interval).unwrap();
        let mut sheet = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
        let input = solidcore_convert::surface(&SurfaceRecord::Plane {
            origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.],
        }).unwrap();
        let (surface, domain) = solidcore::surface::from_parameters::from_parameters(k, &input, [[-1., 2.], [-1., 1.]]).unwrap();
        face_on(k, &mut sheet, surface, &domain).unwrap();
        let face = sheet.face_list()[0];
        let geometry = Geometry { crossing: Some(EdgeFaceInput { wire, edge, sheet, face, domain, edge_zone }), ..Default::default() };
        let input = geometry.crossing.as_ref().unwrap();
        let mut m = ProtoTopologyManager::new(k, (handle, &input.wire), (handle, &input.sheet), handle, 1e-5, 0.001, -1.).unwrap();
        let mut observe = |fraction: f64| {
            let t = interval.min() + fraction * (interval.max() - interval.min());
            let position = edge::curve(&input.wire, edge).unwrap().unwrap().evaluate_point(k, t).unwrap();
            let mut a = PointClassification::new(1e-5);
            a.set_class_object(PointClassType::Edge, Some(Handle(0, ClassObjectKind::Edge)));
            a.set_t_param(t, false);
            let mut b = PointClassification::new(1e-5);
            b.set_class_object(PointClassType::Face, Some(Handle(0, ClassObjectKind::Face)));
            b.set_uv_param(Point2::new(position.x, 0.));
            if swap { std::mem::swap(&mut a, &mut b); }
            m.find_or_create_proto_vertex_crossing(k, &geometry, &mut a, &mut b, None, [false; 2]).unwrap()
        };
        let (a, first_new) = observe(if bows { 0.08 } else { 0.4 });
        let (b, second_new) = observe(if bows { 0.92 } else { 0.6 });
        let a = a.unwrap();
        let b = b.unwrap();
        let start = m.proto_vertex(a).unwrap();
        let finish = m.proto_vertex(b).unwrap();
        super::row(&format!("proto-edge-face-crossing-{name}"), [
            flag(first_new), flag(second_new), flag(a == b), m.proto_vertices().len() as f64,
            start.position().x, finish.position().x, start.num_vertex_definitions() as f64,
        ]);
    }
}

fn multiple_edge_contacts(k: &Kernel) {
    let disjoint = [(1., 1.), (2., 0.), (3., 0.), (4., 1.), (6., 1.), (7., 0.), (8., 0.), (9., 1.)];
    let mut reversed = disjoint;
    reversed.reverse();
    for (name, points) in [
        ("disjoint", disjoint.as_slice()), ("disjoint-reversed", reversed.as_slice()),
        ("mixed", &[(1., 1.), (2., 0.), (3., 0.), (4., 1.), (6., -1.), (7., -1.)]),
        ("adjacent", &[(1., 1.), (2., 0.), (3., 0.), (4., 0.), (5., 1.)]),
        ("crosses-overlap", &[(1., 1.), (2., 0.), (6., 0.), (7., 1.), (4., -1.), (8., -1.)]),
        ("retraced", &[(2., 1.), (2., 0.), (4., 0.), (2., 0.), (2., -1.)]),
        ("crosses-retrace", &[(1., 2.), (2., 0.), (6., 0.), (2., 0.), (1., 1.), (7., -1.), (8., -1.)]),
    ] {
        let mut knots: Vec<f64> = (0..points.len()).map(|i| i as f64).collect();
        knots.insert(0, 0.);
        knots.push((points.len() - 1) as f64);
        let net = solidcore_convert::curve(&CurveRecord::Spline {
            knots, points: points.iter().map(|&(x, y)| [x, y, 0.]).collect(),
        }).unwrap();
        let polyline = solidcore::curve::from_parameters::from_parameters(k, &net, [0., (points.len() - 1) as f64])
            .unwrap().curve;
        let baseline = line([0.; 3], [10., 0., 0.]);
        let domain = baseline.natural_interval();
        let hits = baseline.global_curve_intersect::<NoObject>(k, &domain, &polyline, &polyline.natural_interval(),
            1e-5, &CurveIntersectOptions::default()).unwrap();
        let mut spans = Vec::new();
        let mut crossings = Vec::new();
        let x = |t: f64| 10. * (t - domain.min()) / (domain.max() - domain.min());
        for hit in hits.as_slice() {
            let begin = x(hit.start.param(0).unwrap());
            if hit.solution_type == SolutionType::RangeOfValues {
                let end = x(hit.end.param(0).unwrap());
                let reversed = hit.end.param(1).unwrap() < hit.start.param(1).unwrap();
                spans.push([begin, end, flag(reversed)]);
            } else if hit.solution_type == SolutionType::SingleValue {
                crossings.push(begin);
            }
        }
        spans.sort_by(|a, b| a[0].total_cmp(&b[0]));
        crossings.sort_by(f64::total_cmp);
        super::row(&format!("proto-edge-contacts-{name}"), [spans.len() as f64, crossings.len() as f64]
            .into_iter().chain(spans.into_iter().flatten()).chain(crossings));
    }
}

fn overlapping_edge_splits(k: &Kernel) {
    for (name, from, to) in [
        ("forward", 6., 16.), ("reverse", 16., 6.), ("contained", 3., 7.),
        ("whole", 0., 10.), ("short", 9.99995, 20.),
    ] {
        let (mut m, mut geometry, a) = setup(k, 1e-5, false);
        let mut vertex = |x| {
            let point = Point3::new(x, 0., 0.);
            let v = m.new_proto_vertex(point, 1e-5).unwrap();
            m.add_proto_vertex(v);
            let pc = geometry.brep_point_3d_classify(k, Handle(0, ClassObjectKind::Other), point, 1e-5, true).unwrap();
            let def = VertexDefinition::new(k, &geometry, &pc, &region(1), point, 1e-5, 1e-9, None).unwrap();
            let def = m.insert_vertex_definition(def).unwrap();
            m.add_vertex_definition(v, def).unwrap();
            v
        };
        let b = vertex(10.);
        let c = vertex(from);
        let d = vertex(to);
        let first = create_edge(k, &mut m, &mut geometry, [a, b], line([0.; 3], [10., 0., 0.]), [region(0), region(1)]);
        let second = create_edge(k, &mut m, &mut geometry, [c, d], line([from, 0., 0.], [to, 0., 0.]), [region(2), region(3)]);
        let result = m.split_intersecting_proto_edges(k, &mut geometry, first, second);
        let combined = m.proto_edges().iter().filter_map(|&id| m.proto_edge(id)).find(|edge| edge.num_edge_definitions() == 2);
        let [start, end, uses] = combined.map_or([0., 0., 0.], |edge| {
            let start = m.proto_vertex(edge.start_proto_vertex().unwrap()).unwrap();
            let end = m.proto_vertex(edge.end_proto_vertex().unwrap()).unwrap();
            [start.position().x, end.position().x, (start.proto_edges().len() + end.proto_edges().len()) as f64]
        });
        super::row(&format!("proto-edge-overlap-{name}"), [
            flag(result.is_ok()), flag(combined.is_some()), m.proto_edges().len() as f64,
            m.proto_vertices().len() as f64, start, end, uses,
        ]);
    }
}

fn crossing_edge_splits(k: &Kernel) {
    for (name, bottom, shared_end) in [("crossing", -1., false), ("tee", 0., false), ("shared-end", 0., true)] {
        let (mut m, mut geometry, start) = setup(k, 1e-5, false);
        let mut vertex = |x, y| {
            let v = m.new_proto_vertex(Point3::new(x, y, 0.), 1e-5).unwrap();
            m.add_proto_vertex(v);
            v
        };
        let end = vertex(2., 0.);
        let x = if shared_end { 2. } else { 1. };
        let other_start = if shared_end { end } else { vertex(x, bottom) };
        let other_end = vertex(x, 1.);
        let a = create_edge(k, &mut m, &mut geometry, [start, end], line([0.; 3], [2., 0., 0.]), [region(0), region(1)]);
        let b = create_edge(k, &mut m, &mut geometry, [other_start, other_end],
            line([x, bottom, 0.], [x, 1., 0.]), [region(0), region(1)]);
        let old_count = m.proto_edges().len();
        m.split_intersecting_proto_edges(k, &mut geometry, a, b).unwrap();
        let meeting = m.proto_vertex(m.proto_edge(a).unwrap().end_proto_vertex().unwrap()).unwrap();
        super::row(&format!("proto-edge-split-{name}"), [
            (m.proto_edges().len() - old_count) as f64, meeting.position().x, meeting.position().y,
            meeting.proto_edges().len() as f64,
        ]);
    }
}

fn edge_splits(k: &Kernel) {
    let (mut m, mut geometry, start) = setup(k, 1e-5, false);
    let end = m.new_proto_vertex(Point3::new(2., 0., 0.), 1e-5).unwrap();
    m.add_proto_vertex(end);
    let make_line = || line([0.; 3], [2., 0., 0.]);
    let edge = create_edge(k, &mut m, &mut geometry, [start, end], make_line(), [region(0), region(1)]);
    let whole = m.proto_edge(edge).unwrap().xsect_interval();
    let (min, max) = (whole.min(), whole.max());
    let fraction = |t: f64| (t - min) / (max - min);
    let tolerance = m.proto_edge(edge).unwrap().raw_tolerance();
    for (name, parameter) in [("end", max), ("near-end", max - tolerance / 4.), ("definition-zone", max - 2. * tolerance)] {
        let (vertex, upper) = m.proto_edge_split(k, &mut geometry, edge, parameter).unwrap();
        super::row(&format!("proto-edge-split-{name}"), [
            fraction(parameter), flag(vertex.is_none() && upper.is_none()),
            m.proto_edges().len() as f64, m.proto_edge(edge).unwrap().num_edge_definitions() as f64,
        ]);
    }
    let curve = geometry.insert_curve(make_line()).unwrap();
    let wide = m.insert_edge_definition(EdgeDefinition::new(Some(curve), whole,
        Handle(0, ClassObjectKind::Region), Handle(1, ClassObjectKind::Region), 10. * tolerance, None, None, None)).unwrap();
    m.add_edge_definition(k, &mut geometry, edge, wide).unwrap();
    let d = max - 20. * tolerance;
    let (vertex, upper) = m.proto_edge_split(k, &mut geometry, edge, d).unwrap();
    let (vertex, upper) = (vertex.unwrap(), upper.unwrap());
    let lower_edge = m.proto_edge(edge).unwrap();
    let upper_edge = m.proto_edge(upper).unwrap();
    let wide_interval = m.edge_def(wide).unwrap().xsect_interval();
    super::row("proto-edge-split-mixed", [
        fraction(d), fraction(lower_edge.xsect_interval().min()), fraction(lower_edge.xsect_interval().max()),
        fraction(upper_edge.xsect_interval().min()), fraction(upper_edge.xsect_interval().max()),
        lower_edge.num_edge_definitions() as f64, upper_edge.num_edge_definitions() as f64,
        fraction(wide_interval.min()), fraction(wide_interval.max()),
        flag(lower_edge.end_proto_vertex() == Some(vertex) && upper_edge.start_proto_vertex() == Some(vertex)),
        flag(upper_edge.end_proto_vertex() == Some(end)),
        m.proto_vertex(vertex).unwrap().proto_edges().len() as f64, m.proto_vertex(end).unwrap().proto_edges().len() as f64,
    ]);
}

fn setup(k: &Kernel, tolerance: f64, fixed: bool) -> (ProtoTopologyManager<Handle>, Geometry, ProtoVertexId) {
    let empty = Brep::new();
    let handle = Handle(0, ClassObjectKind::Other);
    let mut m = ProtoTopologyManager::new(k, (handle, &empty), (handle, &empty), handle, 1e-5, 0.01, -1.).unwrap();
    let geometry = Geometry::default();
    let vertex = m.new_proto_vertex(Point3::ZERO, 1e-5).unwrap();
    m.add_proto_vertex(vertex);
    let mut a = PointClassification::new(1e-5);
    if fixed { a.set_class_object(PointClassType::Vertex, Some(Handle(0, ClassObjectKind::Vertex))); }
    else { a.set_class_object(PointClassType::Point, Some(Handle(0, ClassObjectKind::Point))); }
    let b = region(1);
    let def = VertexDefinition::new(k, &geometry, &a, &b, Point3::ZERO, tolerance, 1e-9, None).unwrap();
    let def = m.insert_vertex_definition(def).unwrap();
    m.add_vertex_definition(vertex, def).unwrap();
    (m, geometry, vertex)
}

fn append(k: &Kernel, m: &mut ProtoTopologyManager<Handle>, geometry: &mut Geometry, vertex: ProtoVertexId, curve: Curve) -> ProtoEdgeId {
    create_edge(k, m, geometry, [vertex; 2], curve, [region(0), region(1)])
}

fn create_edge(k: &Kernel, m: &mut ProtoTopologyManager<Handle>, geometry: &mut Geometry,
    ends: [ProtoVertexId; 2], curve: Curve, sources: [PointClassification<Handle>; 2]) -> ProtoEdgeId {
    let ivl = curve.natural_interval();
    let handle = geometry.insert_curve(curve).unwrap();
    let mut cc = CurveClassification::new(k);
    cc.set_curve(Some(handle), false);
    let mut a = CurveInterval::with_interval(k, &ivl, Some(&cc));
    let mut b = CurveInterval::with_interval(k, &ivl, Some(&cc));
    a.mid = sources[0];
    b.mid = sources[1];
    m.create_proto_edge(k, geometry, Some(ends[0]), Some(ends[1]), &cc, &a, &cc, &b).unwrap()
}

fn resolve(name: &str, k: &Kernel, m: &mut ProtoTopologyManager<Handle>, geometry: &mut Geometry, vertex: ProtoVertexId, curve: Curve) {
    let edge = append(k, m, geometry, vertex, curve);
    let result = m.resolve_proto_edge(k, geometry, edge);
    let v = m.proto_vertex(vertex).unwrap();
    let def = m.vertex_def(v.vertex_definitions()[0]).unwrap();
    super::row(&format!("proto-loop-{name}"), [
        flag(result.is_ok()), m.proto_edge(edge).unwrap().num_edge_definitions() as f64,
        flag(v.absorbed_proto_edge()), v.num_vertex_definitions() as f64, def.position().x, def.tolerance(k),
    ]);
}

fn region(id: usize) -> PointClassification<Handle> {
    let mut pc = PointClassification::new(1e-5);
    pc.set_class_object(PointClassType::Region, Some(Handle(id, ClassObjectKind::Region)));
    pc
}

fn line(a: [f64; 3], b: [f64; 3]) -> Curve {
    Curve::from(Line::create_line_segment(3, Vec3::from_array(a), Vec3::from_array(b), None).unwrap())
}

fn bulge(k: &Kernel) -> Curve {
    let input = CurveRecord::Spline { knots: vec![0., 0., 0., 1., 1., 1.],
        points: vec![[0.; 3], [0.001, 0.001, 0.], [5e-5, 0., 0.]] };
    let input = solidcore_convert::curve(&input).unwrap();
    solidcore::curve::from_parameters::from_parameters(k, &input, [0., 1.]).unwrap().curve
}

fn flag(value: bool) -> f64 { f64::from(u8::from(value)) }

fn edge_lookup_and_transfer(k: &Kernel) {
    let (mut m, mut geometry, a) = setup(k, 1e-5, false);
    let b = m.new_proto_vertex(Point3::new(2., 0., 0.), 1e-5).unwrap();
    let c = m.new_proto_vertex(Point3::new(3., 0., 0.), 1e-5).unwrap();
    for id in [b, c] { m.add_proto_vertex(id); }
    let first = create_edge(k, &mut m, &mut geometry, [a, b], line([0.; 3], [2., 0., 0.]), [region(0), region(1)]);
    for (name, ends, curve, sources) in [
        ("reverse-identical", [b, a], line([2., 0., 0.], [0.; 3]), [region(0), region(1)]),
        ("same-shape", [a, b], line([0.; 3], [2., 0., 0.]), [region(2), region(1)]),
        ("different-shape", [a, b], line([0., 0.03, 0.], [2., 0.03, 0.]), [region(0), region(1)]),
        ("different-ends", [a, c], line([0.; 3], [2., 0., 0.]), [region(0), region(1)]),
    ] {
        let ivl = curve.natural_interval();
        let handle = geometry.insert_curve(curve).unwrap();
        let result = m.find_proto_edge(k, &geometry, Some(ends[0]), Some(ends[1]), &sources[0], &sources[1], Some(handle), &ivl).unwrap();
        super::row(&format!("proto-edge-lookup-{name}"), [flag(result.0 == Some(first)), flag(result.1)]);
    }

    let rev = create_edge(k, &mut m, &mut geometry, [b, a], line([2., 0., 0.], [0.; 3]), [region(2), region(1)]);
    let next = create_edge(k, &mut m, &mut geometry, [b, c], line([2., 0., 0.], [3., 0., 0.]), [region(0), region(1)]);
    let plane = m.new_proto_face(None, None, &[]).unwrap();
    m.add_proto_face(plane);
    m.relate_coincident_pf(first, plane).unwrap();
    m.relate_coincident_pf(rev, plane).unwrap();
    m.proto_edge_mut(rev).unwrap().set_raw_tolerance(2e-5);
    m.proto_edge_mut(rev).unwrap().add_overlapping_pe(next);
    m.proto_edge_mut(next).unwrap().add_overlapping_pe(rev);
    let group = m.overlapping_pe_group(rev).unwrap();
    super::row("proto-edge-overlap-group", [group.len() as f64, flag(group.as_slice() == [next, rev])]);
    m.combine_proto_edge(k, &mut geometry, first, rev).unwrap();
    m.remove_proto_edge(k, rev).unwrap();
    m.forget_proto_edge(rev);
    m.delete_proto_edge_object(rev);
    let kept = m.proto_edge(first).unwrap();
    let attached = m.edge_def(kept.edge_definitions()[1]).unwrap();
    let support = geometry.curve(attached.xsect_curve_3d().unwrap()).unwrap();
    let interval = attached.xsect_interval();
    super::row("proto-edge-combine", [
        kept.num_edge_definitions() as f64, kept.raw_tolerance(),
        support.evaluate_point(k, interval.min()).unwrap().x, support.evaluate_point(k, interval.max()).unwrap().x,
        flag(kept.overlapping_pes().contains(&next)), m.proto_face(plane).unwrap().coinc_proto_edges().len() as f64,
        m.proto_vertex(a).unwrap().num_proto_edges() as f64, m.proto_vertex(b).unwrap().num_proto_edges() as f64,
    ]);
}

fn definition_choice(k: &Kernel) {
    let pc = |source: Handle, class| {
        let mut pc = PointClassification::new(1e-5);
        pc.set_class_object(class, Some(source));
        pc
    };
    let edge_pc = pc(Handle(7, ClassObjectKind::Edge), PointClassType::Edge);
    let face = pc(Handle(3, ClassObjectKind::Face), PointClassType::Face);
    let other_face = pc(Handle(4, ClassObjectKind::Face), PointClassType::Face);
    let unrelated = pc(Handle(5, ClassObjectKind::Face), PointClassType::Face);
    for (name, plane, start, end) in [
        ("dominates", face, [0., 5e-6, 0.], [2., 5e-6, 0.]),
        ("offset", face, [0., 3e-5, 0.], [2., 3e-5, 0.]),
        ("shifted", face, [0.2, 0., 0.], [2.2, 0., 0.]),
        ("unrelated", unrelated, [0.; 3], [2., 0., 0.]),
    ] {
        let (mut m, mut geometry, a) = setup(k, 1e-5, false);
        geometry.edge_faces.push((7, 3));
        let b = m.new_proto_vertex(Point3::new(2., 0., 0.), 1e-5).unwrap();
        m.add_proto_vertex(b);
        let e = create_edge(k, &mut m, &mut geometry, [a, b], line([0.; 3], [2., 0., 0.]), [edge_pc, other_face]);
        let f = create_edge(k, &mut m, &mut geometry, [a, b], line(start, end), [plane, other_face]);
        let e = m.proto_edge(e).unwrap().edge_definitions()[0];
        let f = m.proto_edge(f).unwrap().edge_definitions()[0];
        let forward = m.can_combine_edge_definitions_within(k, &geometry, e, f, 1.).unwrap();
        let reverse = m.can_combine_edge_definitions_within(k, &geometry, f, e, 1.).unwrap();
        let estimated = m.can_combine_edge_definitions(k, &geometry, e, f).unwrap();
        super::row(&format!("proto-definition-{name}"), [forward as f64, reverse as f64, estimated as f64]);
    }
}
