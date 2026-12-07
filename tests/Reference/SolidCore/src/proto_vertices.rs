use solidcore::{
    Brep, EntityRef, Kernel, Point2, Vec3,
    curve::curve::Curve,
    geom::{extent1d::Extent1d, tol::USE_DEFAULT},
    intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification},
    math::Point3,
    primitive::api_primitives::{create_box, create_cone, create_cylinder, create_sphere},
    surface::{from_parameters::from_parameters as surface_from_parameters, surface::Surface, volume::Volume},
    topology::{edge, brep::{p3::new_brep, sheet::face_on},
        proto_topology::p1::proto::{DeclaredContact, ProtoTopologyManager, ProtoVertexId, VertexDefinition}},
};
use solidcore_record::brep::Surface as SurfaceRecord;

#[derive(Clone, Copy, PartialEq)]
struct Handle(ClassObjectKind);

impl ClassObject for Handle {
    fn class_kind(&self) -> ClassObjectKind { self.0 }
}

struct Geometry;

impl ClassGeometry<Handle> for Geometry {
    fn curve(&self, _: Handle) -> Option<&Curve> { None }
    fn surface(&self, _: Handle) -> Option<&Surface> { None }
    fn volume(&self, _: Handle) -> Option<&Volume> { None }
    fn point(&self, _: Handle) -> Option<Point3> { None }
}

fn manager(k: &Kernel) -> ProtoTopologyManager<Handle> {
    let empty = Brep::new();
    let handle = Handle(ClassObjectKind::Other);
    ProtoTopologyManager::new(k, (handle, &empty), (handle, &empty), handle, 1e-5, 1e-3, -1.).unwrap()
}

fn x(at: f64) -> Point3 { Point3::new(at, 0., 0.) }

fn vertex(k: &Kernel, m: &mut ProtoTopologyManager<Handle>, position: f64, tolerance: f64, definitions: &[f64]) -> ProtoVertexId {
    let id = m.new_proto_vertex(x(position), tolerance).unwrap();
    m.add_proto_vertex(id);
    let mut pc = PointClassification::new(tolerance);
    pc.set_class_object(PointClassType::Point, Some(Handle(ClassObjectKind::Point)));
    for &at in definitions {
        let definition = VertexDefinition::new(k, &Geometry, &pc, &pc, x(at), tolerance, 1., None).unwrap();
        let def_id = m.insert_vertex_definition(definition).unwrap();
        m.add_vertex_definition(id, def_id).unwrap();
    }
    id
}

fn bit(value: bool) -> f64 { f64::from(u8::from(value)) }

pub(super) fn run() {
    let mut k = Kernel::default();
    lookup(&k);
    combine(&k);
    sweep(&k);
    place(&mut k);
}

fn lookup(k: &Kernel) {
    let mut m = manager(k);
    let first = vertex(k, &mut m, 0., 1e-5, &[]);
    let find = |m: &ProtoTopologyManager<Handle>, at| m.find_proto_vertex_within(k, x(at), 1e-5, None).unwrap();
    let narrow = [bit(find(&m, 0.9e-5) == Some(first)), bit(find(&m, 1.5e-5).is_some())];
    m.proto_vertex_mut(first).unwrap().set_raw_tolerance(2e-5);
    let wide = [bit(find(&m, 1.5e-5) == Some(first)), bit(find(&m, 2.1e-5).is_some())];
    let second = vertex(k, &mut m, 4e-5, 2e-5, &[]);
    let ties = [bit(find(&m, 2e-5) == Some(first)), bit(find(&m, 3e-5) == Some(second))];
    m.set_declared_contacts(vec![DeclaredContact::of_point(Point3::ZERO, 0.002)]);
    let declared = [bit(find(&m, 3e-4).is_some()), bit(find(&m, 0.0015).is_some())];
    super::row("proto-vertex-lookup", narrow.into_iter().chain(wide).chain(ties).chain(declared));
}

fn combine(k: &Kernel) {
    let mut m = manager(k);
    let keep = vertex(k, &mut m, 1e-5, 1e-5, &[0., 2e-5]);
    let gone = vertex(k, &mut m, 1e-4, 2e-5, &[1e-4]);
    let far = vertex(k, &mut m, 3e-3, 1e-5, &[3e-3]);
    m.proto_vertex_mut(gone).unwrap().absorb(&[x(6e-4)], false);
    m.note_region(gone, DeclaredContact::of_crossing(x(1e-4), 1e-6, Vec3::X, Some((4e-4, 0.)), 1e-3));
    let make = |m: &mut ProtoTopologyManager<Handle>, a, b| {
        let edge = m.new_proto_edge(k, Some(a), Some(b), Extent1d::from_min_max(0., 1.)).unwrap();
        m.add_proto_edge(edge);
        m.proto_vertex_mut(a).unwrap().add_proto_edge(edge);
        m.proto_vertex_mut(b).unwrap().add_proto_edge(edge);
        edge
    };
    let loop_edge = make(&mut m, keep, gone);
    let outgoing = make(&mut m, gone, far);
    m.combine_proto_vertex(keep, gone).unwrap();
    m.proto_vertex_mut(gone).unwrap().clear_vertex_definitions();
    m.remove_proto_vertex(gone).unwrap();
    m.delete_proto_vertex_object(gone);
    let result = m.proto_vertex(keep).unwrap();
    let loop_edge = m.proto_edge(loop_edge).unwrap();
    let outgoing = m.proto_edge(outgoing).unwrap();
    super::row("proto-vertex-combine", [
        m.proto_vertices().len() as f64, result.position().x, result.raw_tolerance(),
        bit(result.absorbed_unbounded()), result.num_vertex_definitions() as f64, result.num_proto_edges() as f64,
        bit(loop_edge.start_proto_vertex() == Some(keep) && loop_edge.end_proto_vertex() == Some(keep)),
        bit(outgoing.start_proto_vertex() == Some(keep) && outgoing.end_proto_vertex() == Some(far)),
    ]);

    let mut m = manager(k);
    let keep = vertex(k, &mut m, 0., 1e-6, &[0.]);
    let gone = vertex(k, &mut m, 1e-4, 1e-6, &[]);
    m.note_region(gone, DeclaredContact::of_crossing(x(1e-4), 1e-6, Vec3::X, Some((4e-4, 0.)), 1e-3));
    m.combine_proto_vertex(keep, gone).unwrap();
    m.remove_proto_vertex(gone).unwrap();
    m.delete_proto_vertex_object(gone);
    let find = |p| m.find_proto_vertex_within(k, p, 1e-6, None).unwrap();
    super::row("proto-vertex-transfer", [
        bit(find(x(4.5e-4)) == Some(keep)),
        bit(find(Point3::new(4.5e-4, 1e-4, 0.)).is_some()),
        m.proto_vertex(keep).unwrap().position().x,
    ]);
}

fn sweep(k: &Kernel) {
    let mut m = manager(k);
    let a = vertex(k, &mut m, 0., 1e-6, &[0.]);
    let b = vertex(k, &mut m, 0.00035, 1e-6, &[0.00035]);
    let _c = vertex(k, &mut m, 0.0007, 1e-6, &[0.0007]);
    let d = vertex(k, &mut m, 0.0018, 1e-6, &[0.0018]);
    m.note_region(a, DeclaredContact::of_point(Point3::ZERO, 0.00039));
    m.note_region(b, DeclaredContact::of_crossing(x(0.00035), 1e-6, Vec3::X, Some((0.0004, 0.)), 1e-3));
    m.combine_proto_vertices_not_proved_apart(k, false).unwrap();
    let result = m.proto_vertex(a).unwrap();
    super::row("proto-vertex-sweep", [m.proto_vertices().len() as f64,
        bit(m.proto_vertices() == [a, d]), result.position().x, result.num_vertex_definitions() as f64,
        bit(m.find_proto_vertex_within(k, x(0.00073), 1e-6, None).unwrap() == Some(a))]);
}

struct BoundaryGeometry<'a> {
    first: (&'a Brep, EntityRef),
    second: (&'a Brep, EntityRef),
}

impl ClassGeometry<Handle> for BoundaryGeometry<'_> {
    fn curve(&self, _: Handle) -> Option<&Curve> { None }
    fn surface(&self, _: Handle) -> Option<&Surface> { None }
    fn volume(&self, _: Handle) -> Option<&Volume> { None }
    fn point(&self, _: Handle) -> Option<Point3> { None }
    fn topology_entity(&self, handle: Handle) -> Option<(&Brep, EntityRef)> {
        match handle.0 {
            ClassObjectKind::Edge => Some(self.first),
            ClassObjectKind::Face => Some(self.second),
            _ => None,
        }
    }
}

fn place(k: &mut Kernel) {
    let box_body = create_box(k, Point3::ZERO, 10., 6., 4.).unwrap();
    let ends = |k: &Kernel, b: &Brep, e, fractions: [f64; 2]| {
        let range = edge::interval(b, e).unwrap();
        let curve = edge::curve(b, e).unwrap().unwrap();
        fractions.map(|f| curve.evaluate_point(k, range.min() + f * (range.max() - range.min())).unwrap())
    };
    let box_edge = box_body.edge_list().iter().copied().find(|&id| {
        let [a, b] = ends(k, &box_body, id, [0., 1.]);
        (a.z - b.z).abs() > 1. && a.x == b.x && a.y == b.y
    }).unwrap();
    let [at, _] = ends(k, &box_body, box_edge, [0.5, 0.5]);
    let fixed = plane(k, at, false);
    let parallel = plane(k, at, true);
    let offset = Vec3::new(1e-6, 2e-6, -5e-6);
    for (name, body, start, tolerance, swap) in [
        ("planes", &fixed, at + offset, 1e-4, false),
        ("swapped", &fixed, at + offset, 1e-4, true),
        ("too-far", &fixed, at + offset, 1e-7, false),
        ("already-there", &fixed, at, 1e-4, false),
        ("parallel", &parallel, at + offset, 1e-4, false),
    ] {
        placement(name, k, (&box_body, EntityRef::Edge(box_edge)), body, start, tolerance, swap);
    }

    let sphere_origin = at + Vec3::new(0.2, 0., -0.5);
    let sphere = create_sphere(k, sphere_origin, 0.5).unwrap();
    let on_sphere = at + Vec3::new(0., 0., (0.25_f64 - 0.04).sqrt() - 0.5);
    placement("sphere", k, (&box_body, EntityRef::Edge(box_edge)), &sphere, on_sphere + offset, 1e-4, false);

    let cut = plane(k, Point3::ZERO, true);
    for (name, radial) in [
        ("cylinder", create_cylinder(k, Point3::ZERO, 2., 4.).unwrap()),
        ("cone", create_cone(k, Point3::ZERO, 2., 1., 4.).unwrap()),
    ] {
        let rim = radial.edge_list().iter().copied().find(|&id| {
            let [a, b] = ends(k, &radial, id, [0.25, 0.5]);
            a.z.abs() < 1e-10 && b.z.abs() < 1e-10 && a.distance(b) > 0.5
        }).unwrap();
        placement(name, k, (&radial, EntityRef::Edge(rim)), &cut, x(2.) + offset, 1e-4, false);
    }
}

fn plane(k: &mut Kernel, at: Point3, vertical: bool) -> Brep {
    let mut shape = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let input = SurfaceRecord::Plane { origin: [at.x, at.y, at.z], u_axis: [1., 0., 0.],
        v_axis: if vertical { [0., 0., 1.] } else { [0., 1., 0.] } };
    let input = solidcore_convert::surface(&input).unwrap();
    let (support, domain) = surface_from_parameters(k, &input, [[-2., 2.], [-2., 2.]]).unwrap();
    face_on(k, &mut shape, support, &domain).unwrap();
    shape
}

fn placement(name: &str, k: &Kernel, first: (&Brep, EntityRef), second: &Brep, start: Point3, tolerance: f64, swap: bool) {
    let geometry = BoundaryGeometry { first, second: (second, EntityRef::Face(second.face_list()[0])) };
    let mut on_edge = PointClassification::new(tolerance);
    on_edge.set_class_object(PointClassType::Edge, Some(Handle(ClassObjectKind::Edge)));
    on_edge.set_t_param(0., false);
    let mut on_face = PointClassification::new(tolerance);
    on_face.set_class_object(PointClassType::Face, Some(Handle(ClassObjectKind::Face)));
    on_face.set_uv_param(Point2::new(0., 0.));
    let (pc1, pc2) = if swap { (&on_face, &on_edge) } else { (&on_edge, &on_face) };
    let mut feature = VertexDefinition::new(k, &geometry, pc1, pc2, start, tolerance, 1., None).unwrap();
    let moved = feature.place_on_three_surfaces(k, &geometry).unwrap();
    let shift = feature.position() - start;
    super::row(&format!("proto-placement-{name}"), [bit(moved), shift.x, shift.y, shift.z]);
}
