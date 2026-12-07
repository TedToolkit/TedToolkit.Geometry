// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the pinned ops application handlers and the attribute-carrying edit paths.

use solidcore::{EntityRef, Kernel, Vec3,
    geom::{extent2d::Extent2d, tol::USE_DEFAULT},
    geom::attribute::{Attribute, AttributeStore, Behavior, ObjectKey},
    primitive::api_primitives::{create_box, create_cone, create_planar_circle, create_plane},
    surface::surface::SurfaceKind,
    topology::{brep::{p3::{edit_brep, new_brep}, p8::{FaceBuildEnv, create_face_from_surface}}, face::p1::swap_uv}};
use solidcore_ops::{Body, Error, boolean::{BooleanOp, boolean, imprint}, make_box, make_cone, make_cylinder, session,
    stitch::{gather, merge_faces, stitch}};
use solidcore_ops::{offset::offset_surface, trim::remove_faces};
use solidcore_record::brep::{Brep as BrepRecord, Loop};
type Result<T> = solidcore_ops::Result<T>;

#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-ops/src/provenance.rs"]
mod provenance;

#[allow(dead_code)]
mod conical_apex_and_torus_offset;
#[allow(dead_code)]
mod conical_apex_trim;
#[allow(dead_code)]
mod trimmed_analytic_offsets;

// The upstream module is compiled unchanged. This bridge supplies the harness error type.
mod error {
    pub(super) fn status(error: solidcore::SolidError) -> super::Error {
        super::Error::Internal(error.to_string())
    }
}

use provenance::{Carried, Provenance, FIRST_ID, attach, read, take};

#[derive(Clone, Debug, PartialEq)]
struct Tag(i32);

impl Provenance for Tag {
    const ID: u64 = FIRST_ID + 51;
    fn split(&self, child: Option<&Self>) -> Option<Self> {
        (self.0 != 0).then(|| Self(self.0 * 10 + child.map_or(0, |c| c.0)))
    }
    fn merge(&self, result: Option<&Self>) -> Option<Self> {
        (self.0 != 0).then(|| Self(result.map_or(0, |r| r.0) * 100 + self.0))
    }
    fn coincident(&self, onto: Option<&Self>) -> Option<Self> {
        (self.0 != 0).then(|| Self(onto.map_or(0, |o| o.0) * 1000 + self.0))
    }
}

#[derive(Clone, Debug, PartialEq)]
struct Impostor;

impl Provenance for Impostor {
    const ID: u64 = Tag::ID;
    fn split(&self, _: Option<&Self>) -> Option<Self> { None }
    fn merge(&self, _: Option<&Self>) -> Option<Self> { None }
    fn coincident(&self, _: Option<&Self>) -> Option<Self> { None }
}

#[derive(Clone, Debug, PartialEq)]
struct Coverage(i32);

impl Provenance for Coverage {
    const ID: u64 = FIRST_ID + 54;
    fn split(&self, _: Option<&Self>) -> Option<Self> { Some(self.clone()) }
    fn merge(&self, survivor: Option<&Self>) -> Option<Self> {
        Some(Self(self.0 | survivor.map_or(0, |s| s.0)))
    }
    fn coincident(&self, onto: Option<&Self>) -> Option<Self> { self.merge(onto) }
}

fn main() -> std::result::Result<(), Box<dyn std::error::Error>> {
    session::set_thread_fixes(solidcore::kernel::UpstreamFixes::NAMES.iter().copied())?;
    if std::env::args().nth(1).as_deref() == Some("boolean-provenance") {
        return capture_boolean_provenance();
    }
    take::<Tag>()?;
    take::<Tag>()?;
    emit("registration", [FIRST_ID as i32, i32::from(matches!(take::<Impostor>(), Err(Error::Argument)))]);

    let mut store = AttributeStore::default();
    let [a, b, c, d, e, f, g, h, z] = [1, 2, 3, 4, 5, 6, 7, 8, 9].map(ObjectKey);
    let on = |store: &mut AttributeStore, object, value| {
        let handle = store.insert(Attribute::application(Tag::ID, Behavior::Copy, Carried(Tag(value)))).unwrap();
        store.add_attribute(object, handle).unwrap();
        handle
    };
    let get = |store: &AttributeStore, object| {
        store.find_attribute(object, Tag::ID).and_then(|handle| store.get(handle))
            .and_then(|a| a.application_value::<Carried<Tag>>()).map_or(-1, |tag| tag.0.0)
    };
    let from = on(&mut store, a, 2);
    on(&mut store, b, 5);
    store.split(from, a, a, b)?;
    store.split(from, a, c, a)?;
    emit("split", [get(&store, a), get(&store, b), get(&store, c)]);
    let d_handle = on(&mut store, d, 3);
    on(&mut store, e, 7);
    store.merge(d_handle, d, e, d)?;
    let zero = on(&mut store, z, 0);
    store.merge(d_handle, d, z, d)?;
    emit("merge", [get(&store, d), get(&store, e), get(&store, z)]);
    let source = on(&mut store, f, 4);
    on(&mut store, g, 9);
    store.coincident(source, f, g)?;
    store.coincident(zero, z, g)?;
    store.coincident(source, f, h)?;
    emit("coincident", [get(&store, f), get(&store, g), get(&store, h)]);

    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let body = Body::from_kernel(create_box(&mut k, Vec3::ZERO, 1., 1., 1.)?);
    let (_, order) = body.to_record()?;
    attach(&mut body.kernel(), EntityRef::Face(order.faces[0]), Tag(10))?;
    attach(&mut body.kernel(), EntityRef::Face(order.faces[0]), Tag(11))?;
    attach(&mut body.kernel(), EntityRef::Edge(order.edges[0]), Tag(12))?;
    let (copy, mapped) = body.copy_with_order(&order)?;
    {
        let copy = copy.kernel();
        emit("copy", [read::<Tag>(&copy, EntityRef::Face(mapped.faces[0])).unwrap().0,
            read::<Tag>(&copy, EntityRef::Edge(mapped.edges[0])).unwrap().0]);
    }

    let first = Body::from_kernel(create_plane(&mut k, Vec3::ZERO, 1., 2.)?);
    let second = Body::from_kernel(create_plane(&mut k, Vec3::new(1., 0., 0.), 1., 1.)?);
    for (key, parts) in [("stitch-long-first", [&first, &second]), ("stitch-short-first", [&second, &first])] {
        let gathered = gather(&parts)?;
        let (record, order) = gathered.to_record()?;
        for (i, &id) in order.edges.iter().enumerate() {
            let [a, b] = record.edges[i].vertices.map(|v| record.vertices[v as usize].point);
            if a[0] == 1. && b[0] == 1. {
                attach(&mut gathered.kernel(), EntityRef::Edge(id), Tag(if (a[1] - b[1]).abs() > 1. { 2 } else { 3 }))?;
            }
        }
        let (sewn, _) = stitch(gathered, 1e-6)?;
        let (_, order) = sewn.to_record()?;
        let held = sewn.kernel();
        let mut values: Vec<_> = order.edges.iter()
            .filter_map(|&edge| read::<Tag>(&held, EntityRef::Edge(edge))).map(|p| p.0).collect();
        values.sort_unstable();
        emit(key, values);
    }

    capture_cleanup()?;
    capture_face_selections()?;
    capture_vertices(&mut k)?;
    capture_apex_provenance(&mut k)?;
    for (name, height, hole, swapped, narrowing) in conical_apex_trim::CASES {
        let (sheet, distance) = conical_apex_trim::case_sheet(&mut k, name, height, hole, swapped, narrowing)?;
        capture_tagged_offset(&sheet, 0, distance, &format!("trim-apex-{name}"), false)?;
    }
    Ok(())
}

fn capture_boolean_provenance() -> std::result::Result<(), Box<dyn std::error::Error>> {
    for (key, size, shift, tool_size, operation) in [
        ("imprint", [2.; 3], [1., -1., -1.], [4.; 3], None),
        ("imprint-identical", [2.; 3], [0.; 3], [2.; 3], None),
        ("imprint-opposed", [2.; 3], [2., 0., 0.], [2.; 3], None),
        ("imprint-edge-contact", [2.; 3], [2., 2., 0.], [2.; 3], None),
        ("imprint-point-contact", [2.; 3], [2.; 3], [2.; 3], None),
        ("imprint-partial", [2.; 3], [1., 0., 0.], [2.; 3], None),
        ("imprint-partial-opposed", [2.; 3], [2., 1., 0.], [2.; 3], None),
        ("imprint-sheet-overlap", [2.; 3], [1., 0., 0.], [2.; 3], None),
        ("imprint-sheet-inset", [4.; 3], [1., 1., 0.], [2.; 3], None),
        ("imprint-saddle-identical", [4.; 3], [0.; 3], [1., 1., 0.], None),
        ("imprint-saddle-strip", [4.; 3], [0.5, 0., 0.], [1., 1., 0.], None),
        ("imprint-saddle-inset", [4.; 3], [0.25, 0.25, 0.], [0.75, 0.75, 0.], None),
        ("imprint-saddle-swapped", [4.; 3], [0.5, 0., 0.], [1., 1., 0.], None),
        ("imprint-saddle-parabolic", [4.; 3], [0.5, 0., 0.], [1., 1., 0.], None),
        ("imprint-disk-identical", [5.; 3], [0.; 3], [5.; 3], None),
        ("imprint-disk-inset", [5.; 3], [0.; 3], [2.; 3], None),
        ("imprint-disk-overlap", [5.; 3], [6., 0., 0.], [5.; 3], None),
        ("transverse-union", [2.; 3], [1.; 3], [2.; 3], Some(BooleanOp::Union)),
        ("transverse-intersection", [2.; 3], [1.; 3], [2.; 3], Some(BooleanOp::Intersect)),
        ("transverse-difference", [2.; 3], [1.; 3], [2.; 3], Some(BooleanOp::Subtract)),
        ("coplanar-union", [2.; 3], [1., 0., 0.], [2.; 3], Some(BooleanOp::Union)),
        ("coplanar-intersection", [2.; 3], [1., 0., 0.], [2.; 3], Some(BooleanOp::Intersect)),
        ("coplanar-difference", [2.; 3], [1., 0., 0.], [2.; 3], Some(BooleanOp::Subtract)),
        ("coplanar-reversed-intersection", [2.; 3], [-1., 0., 0.], [2.; 3], Some(BooleanOp::Intersect)),
        ("coplanar-reversed-difference", [2.; 3], [-1., 0., 0.], [2.; 3], Some(BooleanOp::Subtract)),
        ("coplanar-corner-intersection", [2.; 3], [1., 1., 0.], [2.; 3], Some(BooleanOp::Intersect)),
        ("opposed-union", [2.; 3], [2., 0., 0.], [2.; 3], Some(BooleanOp::Union)),
        ("opposed-union-reversed", [2.; 3], [-2., 0., 0.], [2.; 3], Some(BooleanOp::Union)),
        ("opposed-union-y", [2.; 3], [0., 2., 0.], [2.; 3], Some(BooleanOp::Union)),
        ("opposed-union-z", [2.; 3], [0., 0., 2.], [2.; 3], Some(BooleanOp::Union)),
        ("opposed-long-first", [3., 2., 2.], [3., 0., 0.], [2.; 3], Some(BooleanOp::Union)),
        ("opposed-long-second", [2.; 3], [2., 0., 0.], [3., 2., 2.], Some(BooleanOp::Union)),
        ("opposed-sparse-union", [2.; 3], [2., 0., 0.], [2.; 3], Some(BooleanOp::Union)),
        ("opposed-difference", [2.; 3], [2., 0., 0.], [2.; 3], Some(BooleanOp::Subtract)),
        ("opposed-crease-union", [2.; 3], [0.; 3], [2.; 3], Some(BooleanOp::Union)),
        ("opposed-mixed-crease-union", [2.; 3], [0.; 3], [2.; 3], Some(BooleanOp::Union)),
        ("opposed-partial-difference", [2.; 3], [2., 1., 0.], [2.; 3], Some(BooleanOp::Subtract)),
        ("opposed-reverse-difference", [2.; 3], [-2., -1., 0.], [2.; 3], Some(BooleanOp::Subtract)),
        ("opposed-y-difference", [2.; 3], [0., 2., 1.], [2.; 3], Some(BooleanOp::Subtract)),
        ("opposed-z-difference", [2.; 3], [-1., 0., -2.], [2.; 3], Some(BooleanOp::Subtract)),
        ("opposed-partial-union", [2.; 3], [2., 1., 0.], [2.; 3], Some(BooleanOp::Union)),
        ("opposed-offset-union", [2.; 3], [2., 1., 1.], [2.; 3], Some(BooleanOp::Union)),
        ("opposed-inset-union", [2., 4., 4.], [2., 1., 1.], [2.; 3], Some(BooleanOp::Union)),
        ("opposed-inset-difference", [2., 4., 4.], [2., 1., 1.], [2.; 3], Some(BooleanOp::Subtract)),
        ("contained-difference", [4.; 3], [1.; 3], [1.; 3], Some(BooleanOp::Subtract)),
        ("separate-union", [2.; 3], [4., 0., 0.], [2.; 3], Some(BooleanOp::Union)),
        ("identical-union", [2.; 3], [0.; 3], [2.; 3], Some(BooleanOp::Union)),
    ] {
        let (first, second) = if key.starts_with("imprint-sheet-") {
            let k = &mut Kernel::default();
            (Body::from_kernel(create_plane(k, Vec3::ZERO, size[0], size[1])?),
             Body::from_kernel(create_plane(k, Vec3::new(shift[0], shift[1], shift[2]), tool_size[0], tool_size[1])?))
        } else if key.starts_with("imprint-saddle-") {
            let k = &mut Kernel::default();
            let parabolic = key == "imprint-saddle-parabolic";
            (saddle_sheet(k, &Extent2d::from_bounds(0., 0., 1., 1.), false, parabolic)?,
             saddle_sheet(k, &Extent2d::from_bounds(shift[0], shift[1], tool_size[0], tool_size[1]),
                 key == "imprint-saddle-swapped", parabolic)?)
        } else if key.starts_with("imprint-disk-") {
            let k = &mut Kernel::default();
            (Body::from_kernel(create_planar_circle(k, Vec3::ZERO, size[0])?),
             Body::from_kernel(create_planar_circle(k, Vec3::new(shift[0], shift[1], shift[2]), tool_size[0])?))
        } else {
            (make_box([0.; 3], size)?, make_box(shift, tool_size)?)
        };
        if matches!(key, "opposed-crease-union" | "opposed-mixed-crease-union") {
            let z_shear = if key == "opposed-crease-union" { 0.5 } else { 0. };
            second.transform(&[
                [1., 0.5, z_shear, 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [2., 0., 0., 1.],
            ])?;
        }
        emit_boolean_provenance(key, first, second, operation)?;
    }
    capture_round_boolean_provenance()
}

fn emit_boolean_provenance(key: &str, first: Body, second: Body, operation: Option<BooleanOp>)
    -> std::result::Result<(), Box<dyn std::error::Error>>
{
    let walls_only = key.ends_with("-walls");
    let keep_face = |bounds: [i32; 6]| !walls_only || bounds[2] != bounds[5];
    let keep_first_edge = |bounds: [i32; 6]| !walls_only &&
        (!matches!(key, "rim-crease-sparse" | "rim-shifted-crease-sparse") || bounds[2] != 2 || bounds[5] != 2);
    mark_boolean_body(&first, 100, |[x, _, z]| !walls_only && match key {
        "opposed-sparse-union" => x != 2 || z != 0,
        "rim-crease-sparse" => z != 2,
        _ => true,
    }, keep_face, keep_first_edge)?;
    if operation.is_some() {
        mark_boolean_body(&second, 200, |_| !walls_only, keep_face, |_| !walls_only)?;
    }
    let result = if let Some(op) = operation {
        boolean(first, second, op)?.ok_or("expected a nonempty Boolean result")?
    } else {
        imprint(first, second)?.0
    };
    emit_selection(key, &result)?;
    let (record, order) = result.to_record()?;
    let held = result.kernel();
    let mut rows: Vec<_> = order.vertices.iter().enumerate().map(|(i, &id)| {
        let [x, y, z] = vertex_point(&record, i);
        [x, y, z, read::<Tag>(&held, EntityRef::Vertex(id)).map_or(0, |v| v.0)]
    }).collect();
    rows.sort_unstable();
    emit(&format!("{key}-vertices"), rows.into_iter().flatten());
    if key.starts_with("rim-shifted-") {
        let kernel = Kernel::default();
        let sector = |coordinate: f64| if coordinate.abs() < 1e-8 { 0 } else if coordinate > 0. { 1 } else { -1 };
        let mut edge_sites = Vec::new();
        for (i, &id) in order.edges.iter().enumerate() {
            let edge = held.edge(id)?;
            let midpoint = edge.curve.as_ref().ok_or("expected a round-contact edge curve")?
                .evaluate_point(&kernel, edge.interval.evaluate(0.5))?;
            let [x0, y0, z0, x1, y1, z1] = edge_bounds(&record, i);
            let value = read::<Tag>(&held, EntityRef::Edge(id)).map_or(0, |v| v.0);
            edge_sites.push([x0, y0, z0, x1, y1, z1, sector(midpoint.x), sector(midpoint.y), value]);
        }
        edge_sites.sort_unstable();
        emit(&format!("{key}-edge-sites"), edge_sites.into_iter().flatten());
    }
    Ok(())
}

fn capture_round_boolean_provenance() -> std::result::Result<(), Box<dyn std::error::Error>> {
    let base = [0.; 3];
    let rim = [0., 0., 2.];
    for (key, reverse, operation) in [
        ("rim-crease", false, BooleanOp::Union),
        ("rim-crease-reversed", true, BooleanOp::Union),
        ("rim-crease-sparse", false, BooleanOp::Union),
        ("rim-crease-walls", false, BooleanOp::Union),
        ("rim-contact-difference", false, BooleanOp::Subtract),
    ] {
        let mut first = make_cylinder(base, 3., 2.)?;
        let mut second = make_cone(rim, 3., 1., 4.)?;
        if reverse {
            std::mem::swap(&mut first, &mut second);
        }
        emit_boolean_provenance(key, first, second, Some(operation))?;
    }
    emit_boolean_provenance("rim-frusta-crease", make_cone(base, 2., 3., 2.)?, make_cone(rim, 3., 1., 4.)?, Some(BooleanOp::Union))?;
    emit_boolean_provenance("rim-smooth-cylinder", make_cylinder(base, 3., 2.)?, make_cylinder(rim, 3., 4.)?, Some(BooleanOp::Union))?;
    emit_boolean_provenance("rim-smooth-cylinder-reversed", make_cylinder(rim, 3., 4.)?, make_cylinder(base, 3., 2.)?, Some(BooleanOp::Union))?;
    emit_boolean_provenance("rim-smooth-cylinder-walls", make_cylinder(base, 3., 2.)?, make_cylinder(rim, 3., 4.)?, Some(BooleanOp::Union))?;
    emit_boolean_provenance("rim-smooth-equal", make_cylinder(base, 3., 2.)?, make_cylinder(rim, 3., 2.)?, Some(BooleanOp::Union))?;
    emit_boolean_provenance("rim-smooth-cone", make_cone(base, 2., 3., 2.)?, make_cone(rim, 3., 5., 4.)?, Some(BooleanOp::Union))?;
    let rotate = |body: &Body| body.transform(&[
        [0., 1., 0., 0.], [-1., 0., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.],
    ]);
    for (key, smooth, reverse) in [
        ("rim-shifted-crease", false, false),
        ("rim-shifted-crease-walls", false, false),
        ("rim-shifted-crease-sparse", false, false),
        ("rim-shifted-cylinder", true, false),
        ("rim-shifted-cylinder-walls", true, false),
        ("rim-shifted-cylinder-reversed", true, true),
        ("rim-shifted-cylinder-reversed-walls", true, true),
    ] {
        let mut first = make_cylinder(base, 3., 2.)?;
        let mut second = if smooth { make_cylinder(rim, 3., 4.)? } else { make_cone(rim, 3., 1., 4.)? };
        rotate(&second)?;
        if reverse {
            std::mem::swap(&mut first, &mut second);
        }
        emit_boolean_provenance(key, first, second, Some(BooleanOp::Union))?;
    }
    use solidcore::{eval::Frame, math::Point2, prism::{extrude::extrude_region, profile::{Loop2, Region2, Seg2}}};
    let k = &mut Kernel::default();
    let circle = |radius, sweep| Loop2 { segs: vec![Seg2::Arc { center: Point2::new(0., 0.), radius, start: 0., sweep }] };
    let profile = Region2 { outer: circle(3., std::f64::consts::TAU), holes: vec![circle(2., -std::f64::consts::TAU)] };
    let first_frame = Frame { origin: base, x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    let second_frame = Frame { origin: rim, ..first_frame };
    let first = Body::from_kernel(extrude_region(k, &first_frame, &profile, 0., 2.)?);
    let second = Body::from_kernel(extrude_region(k, &second_frame, &profile, 0., 4.)?);
    emit_boolean_provenance("rim-smooth-annulus", first, second, Some(BooleanOp::Union))?;
    let first = Body::from_kernel(extrude_region(k, &first_frame, &profile, 0., 2.)?);
    let second = Body::from_kernel(extrude_region(k, &second_frame, &profile, 0., 4.)?);
    rotate(&second)?;
    emit_boolean_provenance("rim-shifted-annulus", first, second, Some(BooleanOp::Union))
}

fn saddle_sheet(k: &mut Kernel, domain: &Extent2d, swapped: bool, parabolic: bool) -> solidcore::Result<Body> {
    use solidcore::{
        nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
        surface::surface::Surface,
    };

    let knots = vec![0., 0., 1., 1.];
    let mut net = vec![
        vec![CPoint::new(0., 0., 0., 1.), CPoint::new(0., 4., 0., 1.)],
        vec![CPoint::new(4., 0., 0., 1.), CPoint::new(4., 4., 16., 1.)],
    ];
    let (degree_v, knots_v) = if parabolic {
        net[0].insert(1, CPoint::new(0., 2., 0., 1.));
        net[1].insert(1, CPoint::new(4., 2., 0., 1.));
        (2, vec![0., 0., 0., 1., 1., 1.])
    } else {
        (1, knots.clone())
    };
    let support = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(net, 1, degree_v, knots, knots_v)?, false));
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    let face = edit_brep(k, &mut body, |k, b, scope| {
        let key_of = scope.env.key_of;
        let this_face = |face| key_of(EntityRef::Face(face));
        let mut env = FaceBuildEnv { env: scope.env, marks: &mut scope.marks, this_face: &this_face };
        create_face_from_surface(k, b, Some(support), domain, &mut env)
    })?;
    if swapped {
        swap_uv(k, &mut body, face)?;
    }
    Ok(Body::from_kernel(body))
}

fn mark_boolean_body(
    body: &Body,
    base: i32,
    keep_vertex: impl Fn([i32; 3]) -> bool,
    keep_face: impl Fn([i32; 6]) -> bool,
    keep_edge: impl Fn([i32; 6]) -> bool,
)
    -> std::result::Result<(), Box<dyn std::error::Error>>
{
    let (record, order) = body.to_record()?;
    let mut faces: Vec<_> = (0..order.faces.len()).collect();
    faces.sort_by_key(|&i| face_bounds(&record, i));
    let mut edges: Vec<_> = (0..order.edges.len()).collect();
    edges.sort_by_key(|&i| edge_bounds(&record, i));
    let mut vertices: Vec<_> = (0..order.vertices.len()).collect();
    vertices.sort_by_key(|&i| vertex_point(&record, i));
    let mut held = body.kernel();
    for (rank, i) in faces.into_iter().enumerate() {
        if keep_face(face_bounds(&record, i)) {
            attach(&mut held, EntityRef::Face(order.faces[i]), Tag(base + 1 + rank as i32))?;
        }
    }
    for (rank, i) in edges.into_iter().enumerate() {
        if keep_edge(edge_bounds(&record, i)) {
            attach(&mut held, EntityRef::Edge(order.edges[i]), Tag(base + 1 + rank as i32))?;
        }
    }
    for (rank, i) in vertices.into_iter().enumerate() {
        if keep_vertex(vertex_point(&record, i)) {
            attach(&mut held, EntityRef::Vertex(order.vertices[i]), Tag(base + 1 + rank as i32))?;
        }
    }
    Ok(())
}

fn capture_apex_provenance(k: &mut Kernel) -> std::result::Result<(), Box<dyn std::error::Error>> {
    let center = Vec3::new(2., -3., 4.);
    for (name, base, top, distance, sector, swapped) in [
        ("frustum-start", 1., 2., -1.2, false, false),
        ("frustum-end", 2., 1., -1.2, false, false),
        ("cap-start", 0., 2., 0.5, false, false),
        ("cap-end", 2., 0., 0.5, false, false),
        ("sector-shrink", 1., 2., -1.2, true, false),
        ("sector-shrink-end", 2., 1., -1.2, true, false),
        ("sector-shrink-swapped", 1., 2., 1.2, true, true),
        ("sector-shrink-sparse", 1., 2., -1.2, true, false),
        ("sector-open", 2., 0., -0.5, true, true),
    ] {
        let cone = create_cone(k, center, base, top, 3.)?;
        let wall = cone.face_list().iter().copied().find(|&id| {
            cone.face(id).ok().and_then(|face| face.surface.as_ref())
                .is_some_and(|support| matches!(support.kind(), SurfaceKind::Cone(_)))
        }).ok_or("no conical face")?;
        let (source, wall) = if sector {
            let support = cone.face(wall)?.surface.clone().unwrap();
            let bounds = support.natural_uv_domain_with_nurb(k)?;
            let portion = Extent2d::from_points(bounds.min(), bounds.evaluate(0.5, 1.));
            let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
            let made = edit_brep(k, &mut body, |k, b, scope| {
                let key_of = scope.env.key_of;
                let this_face = |face| key_of(EntityRef::Face(face));
                let mut env = FaceBuildEnv { env: scope.env, marks: &mut scope.marks, this_face: &this_face };
                create_face_from_surface(k, b, Some(support), &portion, &mut env)
            })?;
            let _ = made;
            let face = body.face_list()[0];
            if swapped {
                swap_uv(k, &mut body, face)?;
            }
            (Body::from_kernel(body), face)
        } else {
            (Body::from_kernel(cone), wall)
        };
        let (_, order) = source.to_record()?;
        let selected = order.faces.iter().position(|&id| id == wall).ok_or("missing selection")?;
        capture_tagged_offset(&source, selected, distance, &format!("apex-{name}"), name == "sector-shrink-sparse")?;
    }
    Ok(())
}

fn capture_tagged_offset(source: &Body, selected: usize, distance: f64, key: &str, sparse: bool)
    -> std::result::Result<(), Box<dyn std::error::Error>>
{
    let (record, order) = source.to_record()?;
    {
        let mut kernel = source.kernel();
        attach(&mut kernel, EntityRef::Face(order.faces[selected]), Tag(21))?;
        let mut vertices: Vec<_> = (0..order.vertices.len()).collect();
        vertices.sort_by_key(|&i| point_key(record.vertices[i].point));
        for (rank, i) in vertices.into_iter().enumerate().skip(usize::from(sparse)) {
            attach(&mut kernel, EntityRef::Vertex(order.vertices[i]), Tag(1 + rank as i32))?;
        }
        let mut edges: Vec<_> = (0..order.edges.len()).collect();
        edges.sort_by_key(|&i| endpoints(&record, i).map(point_key));
        for (rank, i) in edges.into_iter().enumerate() {
            attach(&mut kernel, EntityRef::Edge(order.edges[i]), Tag(1 + rank as i32))?;
        }
    }
    emit_apex_tags(&format!("{key}-source"), source)?;
    let (body, closed) = offset_surface(source, &order, &[selected], distance, 0.001)?;
    emit(&format!("{key}-status"), [1, i32::from(closed)]);
    emit_apex_tags(key, &body)?;
    if key.starts_with("trim-apex-") {
        let (_, order) = body.to_record()?;
        let held = body.kernel();
        let k = Kernel::default();
        let mut samples = Vec::new();
        for id in order.edges {
            let curve = solidcore::topology::edge::curve(&held, id)?.ok_or("missing sampled offset edge")?;
            let point = curve.evaluate_point(&k, held.edge(id)?.interval.evaluate(0.37))?;
            let tag = read::<Tag>(&held, EntityRef::Edge(id)).map_or(0, |tag| tag.0);
            samples.extend([point.x, point.y, point.z, f64::from(tag)]);
        }
        emit_real(&format!("{key}-edge-samples"), samples);
    }
    Ok(())
}

fn point_key([x, y, z]: [f64; 3]) -> [i64; 3] {
    [z, x, y].map(|v| (v * 1e8).round() as i64)
}

fn endpoints(record: &BrepRecord, index: usize) -> [[f64; 3]; 2] {
    let mut points = record.edges[index].vertices.map(|v| record.vertices[v as usize].point);
    points.sort_by_key(|&p| point_key(p));
    points
}

fn emit_apex_tags(key: &str, body: &Body) -> std::result::Result<(), Box<dyn std::error::Error>> {
    let (record, order) = body.to_record()?;
    let kernel = body.kernel();
    let mut faces: Vec<_> = order.faces.iter().map(|&id| {
        let face = kernel.face(id).unwrap();
        let kind = match face.surface.as_ref().unwrap().kind() {
            SurfaceKind::Cone(_) => 1,
            SurfaceKind::Sphere(_) => 2,
            _ => 0,
        };
        [kind, read::<Tag>(&kernel, EntityRef::Face(id)).map_or(0, |v| v.0)]
    }).collect();
    faces.sort_unstable();
    emit(&format!("{key}-faces"), faces.into_iter().flatten());
    let mut vertices: Vec<_> = order.vertices.iter().enumerate().map(|(i, &id)|
        (record.vertices[i].point, read::<Tag>(&kernel, EntityRef::Vertex(id)).map_or(0, |v| v.0))).collect();
    vertices.sort_by_key(|&(p, tag)| (point_key(p), tag));
    emit_real(&format!("{key}-vertices"), vertices.into_iter().flat_map(|([x, y, z], tag)| [x, y, z, f64::from(tag)]));
    let mut edges: Vec<_> = order.edges.iter().enumerate().map(|(i, &id)|
        (endpoints(&record, i), read::<Tag>(&kernel, EntityRef::Edge(id)).map_or(0, |v| v.0))).collect();
    edges.sort_by_key(|&(points, tag)| (points.map(point_key), tag));
    emit_real(&format!("{key}-edges"), edges.into_iter().flat_map(|([[x0, y0, z0], [x1, y1, z1]], tag)|
        [x0, y0, z0, x1, y1, z1, f64::from(tag)]));
    Ok(())
}

fn emit_real(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn capture_vertices(k: &mut Kernel) -> std::result::Result<(), Box<dyn std::error::Error>> {
    let stock = make_box([0.; 3], [2.; 3])?;
    let (record, order) = stock.to_record()?;
    mark_vertices(&stock, 0)?;
    emit_vertices("vertex-original", &stock)?;
    let (copied, _) = stock.copy_with_order(&order)?;
    emit_vertices("vertex-copy", &copied)?;
    let drop: Vec<_> = (0..order.faces.len()).filter(|&i| {
        let bounds = face_bounds(&record, i);
        bounds[3..] == [0, 2, 2] || bounds[3..] == [2, 0, 2] || bounds[3..] == [2, 2, 0]
    }).collect();
    assert_eq!(drop.len(), 3);
    emit_vertices("vertex-cut", &remove_faces(&stock, &order, &drop)?)?;
    let end_face = (0..order.faces.len()).find(|&i| {
        let extent = face_bounds(&record, i);
        extent[0] == 2 && extent[3] == 2
    }).unwrap();
    for (name, distance) in [("vertex-extracted", 0.), ("vertex-offset", 1.)] {
        let (result, _) = offset_surface(&stock, &order, &[end_face], distance, 1e-6)?;
        emit_vertices(name, &result)?;
    }

    let first = Body::from_kernel(create_plane(k, Vec3::ZERO, 1., 1.)?);
    let second = Body::from_kernel(create_plane(k, Vec3::new(1., 0., 0.), 1., 1.)?);
    mark_vertices(&first, 0)?;
    mark_vertices(&second, 4)?;
    let gathered = gather(&[&first, &second])?;
    emit_vertices("vertex-gathered", &gathered)?;
    let (sewn, _) = stitch(gathered, 1e-6)?;
    emit_vertices("vertex-sewn", &sewn)?;

    for x in [1, 2] {
        let body = imprint(make_box([0.; 3], [3., 2., 2.])?,
            make_box([f64::from(x), -1., -1.], [4.; 3])?)?.0;
        mark_vertices(&body, 0)?;
        let (_, order) = body.to_record()?;
        let cleaned = merge_faces(body, &order, &[])?;
        emit_vertices(&format!("vertex-cleanup-{x}"), &cleaned)?;
    }
    Ok(())
}

fn mark_vertices(body: &Body, start: usize) -> std::result::Result<(), Box<dyn std::error::Error>> {
    let (record, order) = body.to_record()?;
    let mut vertices: Vec<_> = (0..order.vertices.len()).collect();
    vertices.sort_unstable_by_key(|&i| vertex_point(&record, i));
    let mut held = body.kernel();
    for (rank, i) in vertices.into_iter().enumerate() {
        attach(&mut held, EntityRef::Vertex(order.vertices[i]), Coverage(1 << (start + rank)))?;
    }
    Ok(())
}

fn vertex_point(record: &BrepRecord, index: usize) -> [i32; 3] {
    record.vertices[index].point.map(|value| {
        let integer = value.round() as i32;
        assert!((value - f64::from(integer)).abs() < 1e-8);
        integer
    })
}

fn emit_vertices(name: &str, body: &Body) -> std::result::Result<(), Box<dyn std::error::Error>> {
    let (record, order) = body.to_record()?;
    let kernel = body.kernel();
    let mut rows: Vec<_> = order.vertices.iter().enumerate().map(|(i, &id)| {
        let [x, y, z] = vertex_point(&record, i);
        [x, y, z, read::<Coverage>(&kernel, EntityRef::Vertex(id)).map_or(0, |v| v.0)]
    }).collect();
    rows.sort_unstable();
    emit(name, rows.into_iter().flatten());
    Ok(())
}

fn capture_face_selections() -> std::result::Result<(), Box<dyn std::error::Error>> {
    let source = make_box([0.; 3], [2.; 3])?;
    let (record, order) = source.to_record()?;
    let mut faces: Vec<_> = (0..order.faces.len()).collect();
    faces.sort_unstable_by_key(|&i| face_bounds(&record, i));
    let mut edges: Vec<_> = (0..order.edges.len()).collect();
    edges.sort_unstable_by_key(|&i| edge_bounds(&record, i));
    {
        let mut kernel = source.kernel();
        for (rank, &i) in faces.iter().enumerate() {
            attach(&mut kernel, EntityRef::Face(order.faces[i]), Tag(1 + rank as i32))?;
        }
        for (rank, &i) in edges.iter().enumerate() {
            attach(&mut kernel, EntityRef::Edge(order.edges[i]), Tag(1 + rank as i32))?;
        }
    }
    let on = |axis: usize, value| faces.iter().copied().find(|&i| {
        let extent = face_bounds(&record, i);
        extent[axis] == value && extent[axis + 3] == value
    }).unwrap();
    for (name, selection) in [
        ("remove-adjacent", [on(0, 0), on(2, 0)]),
        ("remove-opposite", [on(0, 0), on(0, 2)]),
    ] {
        emit_selection(name, &remove_faces(&source, &order, &selection)?)?;
    }
    let adjacent = [on(1, 0), on(2, 0)];
    let reversed = [adjacent[1], adjacent[0]];
    for (name, selection, distance) in [
        ("extract-single", &[on(0, 2)][..], 0.),
        ("extract-adjacent", &adjacent[..], 0.),
        ("extract-adjacent-reversed", &reversed[..], 0.),
        ("extract-closed", &faces[..], 0.),
        ("offset-adjacent", &adjacent[..], 1.),
    ] {
        let (made, closed) = offset_surface(&source, &order, selection, distance, 1e-6)?;
        emit(&format!("{name}-closed"), [i32::from(closed)]);
        emit_selection(name, &made)?;
    }
    // The bulk zero-offset join can reuse the first face's tag for later faces.
    // Gathering individually extracted sheets keeps each native face's own tag.
    for (name, selection) in [("selection-adjacent", &adjacent[..]), ("selection-closed", &faces[..])] {
        let sheets = selection.iter().map(|&index| offset_surface(&source, &order, &[index], 0., 1e-6)
            .map(|(sheet, _)| sheet)).collect::<Result<Vec<_>>>()?;
        let parts: Vec<_> = sheets.iter().collect();
        let gathered = gather(&parts)?;
        emit_selection(&format!("{name}-before-stitch"), &gathered)?;
        let (sewn, _) = stitch(gathered, 1e-6)?;
        emit_selection(&format!("{name}-after-stitch"), &sewn)?;
    }
    emit_selection("selection-original", &source)?;
    Ok(())
}

fn emit_selection(name: &str, body: &Body) -> std::result::Result<(), Box<dyn std::error::Error>> {
    let (record, order) = body.to_record()?;
    let kernel = body.kernel();
    let faces = order.faces.iter().enumerate().map(|(i, &id)|
        with_tag(face_bounds(&record, i), read::<Tag>(&kernel, EntityRef::Face(id)).map_or(0, |v| v.0)));
    let edges = order.edges.iter().enumerate().map(|(i, &id)|
        with_tag(edge_bounds(&record, i), read::<Tag>(&kernel, EntityRef::Edge(id)).map_or(0, |v| v.0)));
    emit_entities(&format!("{name}-faces"), faces);
    emit_entities(&format!("{name}-edges"), edges);
    Ok(())
}

fn capture_cleanup() -> std::result::Result<(), Box<dyn std::error::Error>> {
    take::<Coverage>()?;
    for (key, retained) in [("removed", 0), ("single-kept", 1), ("kept", 4)] {
        let body = imprint(make_box([0.; 3], [2.; 3])?, make_box([1., -1., -1.], [4.; 3])?)?.0;
        let (source, order) = body.to_record()?;
        let mut keep = Vec::new();
        {
            let mut kernel = body.kernel();
            let mut faces: Vec<_> = (0..order.faces.len()).collect();
            faces.sort_unstable_by_key(|&i| face_bounds(&source, i));
            for (rank, index) in faces.into_iter().enumerate() {
                attach(&mut kernel, EntityRef::Face(order.faces[index]), Coverage(1 << rank))?;
            }
            let mut edges: Vec<_> = (0..order.edges.len()).collect();
            edges.sort_unstable_by_key(|&i| edge_bounds(&source, i));
            for (rank, index) in edges.into_iter().enumerate() {
                let bounds = edge_bounds(&source, index);
                attach(&mut kernel, EntityRef::Edge(order.edges[index]), Coverage(1 << rank))?;
                if bounds[0] == 1 && bounds[3] == 1 && (retained == 4 || retained == 1 && bounds[2] == 0 && bounds[5] == 0) {
                    keep.push(index);
                }
            }
        }
        assert_eq!(keep.len(), retained);
        let body = merge_faces(body, &order, &keep)?;
        let (result, order) = body.to_record()?;
        let kernel = body.kernel();
        let faces = order.faces.iter().enumerate().map(|(i, &id)|
            with_tag(face_bounds(&result, i), read::<Coverage>(&kernel, EntityRef::Face(id)).map_or(0, |v| v.0)));
        let edges = order.edges.iter().enumerate().map(|(i, &id)|
            with_tag(edge_bounds(&result, i), read::<Coverage>(&kernel, EntityRef::Edge(id)).map_or(0, |v| v.0)));
        emit_entities(&format!("cleanup-{key}-faces"), faces);
        emit_entities(&format!("cleanup-{key}-edges"), edges);
    }
    Ok(())
}

fn face_bounds(record: &BrepRecord, index: usize) -> [i32; 6] {
    let points = record.faces[index].loops.iter().filter_map(|lp| match lp {
        Loop::Edges { edges } => Some(edges),
        _ => None,
    }).flatten().flat_map(|e| record.edges[e.edge as usize].vertices);
    bounds(record, points)
}

fn edge_bounds(record: &BrepRecord, index: usize) -> [i32; 6] {
    bounds(record, record.edges[index].vertices)
}

fn bounds(record: &BrepRecord, vertices: impl IntoIterator<Item = u32>) -> [i32; 6] {
    let mut result = [i32::MAX, i32::MAX, i32::MAX, i32::MIN, i32::MIN, i32::MIN];
    for vertex in vertices {
        for (i, value) in record.vertices[vertex as usize].point.into_iter().enumerate() {
            let integer = value.round() as i32;
            assert!((value - f64::from(integer)).abs() < 1e-8);
            result[i] = result[i].min(integer);
            result[i + 3] = result[i + 3].max(integer);
        }
    }
    result
}

fn with_tag(bounds: [i32; 6], tag: i32) -> [i32; 7] {
    let [x0, y0, z0, x1, y1, z1] = bounds;
    [x0, y0, z0, x1, y1, z1, tag]
}

fn emit_entities(key: &str, entities: impl IntoIterator<Item = [i32; 7]>) {
    let mut rows: Vec<_> = entities.into_iter().collect();
    rows.sort_unstable();
    emit(key, rows.into_iter().flatten());
}

fn emit(key: &str, values: impl IntoIterator<Item = i32>) {
    print!("{key}");
    for value in values { print!("\t{value}"); }
    println!();
}
