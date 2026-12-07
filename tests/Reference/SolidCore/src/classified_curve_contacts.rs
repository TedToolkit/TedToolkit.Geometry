// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays loop crossing reduction and source reach in intersect/curve_class/{p1,p4}.rs.

use solidcore::{
    Brep, EdgeId, EntityRef, FaceId, Kernel, LoopId, Point3, VertexId,
    curve::curve::Curve,
    heal::face_props::LoopObject,
    intersect::{
        curve_class::{CurveClassification, p1::in_reach_region},
        point_class::{ClassGeometry, ClassObject, ClassObjectKind},
    },
    math::Vec3,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::{CPoint, NOW}},
    query::face::p2::{CurveOnClassifyObjects, curve_on_classify},
    surface::{surface::Surface, volume::Volume},
    topology::{EdgeuseId, VertexuseId, edge, edgeuse, face},
};

#[allow(dead_code)]
#[path = "trimmed_face_silhouettes.rs"]
mod fixture;

#[derive(Clone, Copy, PartialEq)]
enum Handle {
    Source,
    Uv,
    Topology(EntityRef),
    EdgeCurve(EdgeId),
    Trim(EdgeuseId),
    Surface(FaceId),
}

impl ClassObject for Handle {
    fn class_kind(&self) -> ClassObjectKind {
        match self {
            Self::Source | Self::Uv | Self::EdgeCurve(_) | Self::Trim(_) => ClassObjectKind::Curve,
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

impl LoopObject for Handle {
    fn from_loop(id: LoopId) -> Self { Self::Topology(EntityRef::Loop(id)) }
    fn as_loop(&self) -> Option<LoopId> {
        match self { Self::Topology(EntityRef::Loop(id)) => Some(*id), _ => None }
    }
    fn as_vertex(&self) -> Option<VertexId> {
        match self { Self::Topology(EntityRef::Vertex(id)) => Some(*id), _ => None }
    }
    fn from_face(id: FaceId) -> Option<Self> { Some(Self::Topology(EntityRef::Face(id))) }
    fn from_face_surface(id: FaceId) -> Option<Self> { Some(Self::Surface(id)) }
}

struct Geometry<'a> {
    body: &'a Brep,
    source: Curve,
    uv: Curve,
}

impl ClassGeometry<Handle> for Geometry<'_> {
    fn curve(&self, handle: Handle) -> Option<&Curve> {
        match handle {
            Handle::Source => Some(&self.source),
            Handle::Uv => Some(&self.uv),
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
        Some(self.body.vertex(handle.as_vertex()?).ok()?.point)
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
    fn loop_id(&self, handle: Handle) -> Option<LoopId> { handle.as_loop() }
}

fn main() -> solidcore::Result<()> {
    let mut k = Kernel::default();
    let (body, face, _, _) = fixture::holed_bowl(&mut k)?;
    let loops: Vec<_> = face::p2::loops(&body, face, false, None)?.into_iter().map(Handle::from_loop).collect();
    for (key, uv) in [
        ("crossing", &[(0., 0.5), (1., 0.5)][..]),
        ("reverse", &[(1., 0.5), (0., 0.5)]),
        ("tangent", &[(0.2, 0.4), (0.8, 0.4)]),
        ("inside", &[(0.45, 0.5), (0.55, 0.5)]),
        ("corner", &[(0.02, 0.12), (0.08, 0.08), (0.14, 0.04)]),
        ("boundary-run", &[(0.3, 0.4), (0.42, 0.4), (0.55, 0.4), (0.55, 0.5)]),
    ] {
        let (source, uv) = on_bowl(uv)?;
        let mut classification = CurveClassification::with_curve_interval(&k, Handle::Source, source.natural_interval(), 1e-6);
        classification.set_uv_curve1(Some(Handle::Uv));
        let geometry = Geometry { body: &body, source, uv };
        curve_on_classify(&k, &body, face, &geometry, true, &mut classification, false, false, true)?;
        let output = classification.get_loop_crossings(&k, &geometry, &loops, None)?;
        if let Some(error) = output.status { return Err(error); }
        for (i, lp) in loops.iter().enumerate() {
            let raw: Vec<_> = output.raw_touches.iter().filter(|t| t.connected_to == Some(*lp)).collect();
            let done: Vec<_> = output.done_touches.iter().filter(|t| t.connected_to == Some(*lp)).collect();
            let mut values = vec![raw.len() as f64, done.len() as f64];
            for t in raw.into_iter().chain(done) {
                values.extend([t.param, f64::from(t.loop_dir.code())]);
            }
            row(&format!("{key}-{i}"), &values);
        }
    }

    let line = from_points(&[[0., 0., 0.], [2., 0., 0.]], 1, 3, vec![0., 0., 1., 1.])?;
    let stationary = from_points(&[[0., 0., 0.], [0., 0., 0.]], 1, 3, vec![0., 0., 1., 1.])?;
    for (key, curve, point, own, across) in [
        ("reach-inside", &line, Vec3::new(1.005, 0.03, 0.01), 0.01, 0.05),
        ("reach-along", &line, Vec3::new(1.025, 0.01, 0.), 0.01, 0.05),
        ("reach-across", &line, Vec3::new(1.005, 0.04, 0.04), 0.01, 0.05),
        ("reach-stationary-inside", &stationary, Vec3::new(0., 0.006, 0.006), 0.01, 0.05),
        ("reach-stationary-outside", &stationary, Vec3::new(0., 0.015, 0.), 0.01, 0.05),
    ] {
        row(key, &[if in_reach_region(&k, curve, 0.5, point, own, across)? { 1. } else { 0. }]);
    }
    Ok(())
}

fn on_bowl(points: &[(f64, f64)]) -> solidcore::Result<(Curve, Curve)> {
    let mut spatial = vec![[points[0].0, points[0].1, points[0].0 * points[0].0 + points[0].1 * points[0].1]];
    for pair in points.windows(2) {
        let [(a, b), (c, d)] = [pair[0], pair[1]];
        spatial.push([(a + c) / 2., (b + d) / 2., a * c + b * d]);
        spatial.push([c, d, c * c + d * d]);
    }
    let uv: Vec<_> = points.iter().map(|&(u, v)| [u, v, 0.]).collect();
    let knots = |degree: usize| {
        let mut values = vec![0.; degree + 1];
        for i in 1..points.len() - 1 { values.extend(vec![i as f64; degree]); }
        values.extend(vec![(points.len() - 1) as f64; degree + 1]);
        values
    };
    Ok((from_points(&spatial, 2, 3, knots(2))?, from_points(&uv, 1, 2, knots(1))?))
}

fn from_points(points: &[[f64; 3]], degree: usize, dimension: u64, knots: Vec<f64>) -> solidcore::Result<Curve> {
    let controls = points.iter().map(|p| CPoint::new(p[0], p[1], p[2], NOW)).collect();
    Ok(Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(controls, degree, knots)?, dimension, false)))
}

fn row(key: &str, values: &[f64]) {
    print!("{key}");
    for v in values { print!("\t{v:.17e}"); }
    println!();
}
