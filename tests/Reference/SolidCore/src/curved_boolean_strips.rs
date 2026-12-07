// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::Kernel;
use solidcore::blend::fillet_section::interval::Ivl;
use solidcore::error::Result;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent2d::Extent2d;
use solidcore::math::{Point2, Point3, Vec3};
use solidcore::nurbs::b_spline_curve::KnotType;
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use solidcore::nurbs::geom::Rectangle;
use solidcore::nurbs::math::{NOW, NOZ, gamma};
use solidcore::nurbs::srf_basic::Surface as NurbSurface;
use solidcore::nurbs::srf_tool::p1::{decompose_to_bez, extract_patch};
use solidcore::surface::implicit::Implicit;
use solidcore::topology::{EdgeId, VertexId};

const OP: &str = "geometry-reference::curved_strip";
const PATCH_SNAP_TOL: f64 = 1e-8;

include!(concat!(env!("OUT_DIR"), "/curved_boolean_strips.rs"));

fn main() -> Result<()> {
    let k = Kernel::default();
    let side_boxes = [
        Extent2d::from_bounds(0., 0., 0., 1.),
        Extent2d::from_bounds(0.5, 0., 0.5, 1.),
        Extent2d::from_bounds(0., 0., 0.5, 0.),
        Extent2d::from_bounds(0., 1., 0.5, 1.),
    ];
    for (name, surface, net, large, small, deviation) in [
        ("plane-strip", Implicit::Plane { origin: Vec3::ZERO, normal: Vec3::Z },
            [Point3::new(0., 0., 0.), Point3::new(0., 1., 0.), Point3::new(1., 0., 1e-3), Point3::new(1., 1., 1e-3)],
            1e-3, 4e-4, 6e-4),
        ("cylinder-strip", Implicit::Cone { origin: Vec3::ZERO, axis: Vec3::Z, radius: 2., tan_angle: 0. },
            [Point3::new(2., 0., 0.), Point3::new(2., 0., 1.), Point3::new(2.002, 0., 0.), Point3::new(2.002, 0., 1.)],
            2.2e-3, 8e-4, 1.5e-3),
        ("cone-strip", Implicit::Cone { origin: Vec3::ZERO, axis: Vec3::Z, radius: 2., tan_angle: 0.25 },
            [Point3::new(2., 0., 0.), Point3::new(2.25, 0., 1.), Point3::new(2.002, 0., 0.), Point3::new(2.252, 0., 1.)],
            2.5e-3, 8e-4, 1.8e-3),
    ] {
        let spline = BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 1, v_degree: 1, control_points: &net, form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &[2, 2], v_multiplicities: &[2, 2], u_knots: &[0., 1.], v_knots: &[0., 1.],
            knot_type: KnotType::Unspecified, weights: Some(&[1.; 4]), uv_domain: None,
        })?;
        let mut observations = vec![];
        for (error, tolerance) in [(0., large), (0., small), (deviation, large), (f64::NAN, large)] {
            observations.push(u8::from(strip_within(&k, &spline, error, &side_boxes, &surface, tolerance)?));
        }
        let mut outside = side_boxes.to_vec();
        outside.push(Extent2d::from_bounds(0., -0.1, 0.5, 0.));
        observations.push(u8::from(strip_within(&k, &spline, 0., &outside, &surface, large)?));
        emit(name, observations);
    }

    let domain = Extent2d::from_bounds(0., 0., 1., 1.);
    let a = Extent2d::from_bounds(0.4, 0.1, 0.45, 0.2);
    let b = Extent2d::from_bounds(0.45, 0.2, 0.5, 0.3);
    let join = |a_uv, b_uv| junction(a, b, a_uv, b_uv, &domain);
    let near = join(Point2::new(0.45, 0.2), Point2::new(0.4501, 0.2)).unwrap();
    emit("junction", [
        near.min().x, near.min().y, near.max().x, near.max().y,
        f64::from(u8::from(join(Point2::new(0.001, 0.2), Point2::new(0.999, 0.2)).is_some())),
        f64::from(u8::from(join(Point2::new(0.4, 0.), Point2::new(0.4, 1.)).is_some())),
        f64::from(u8::from(join(Point2::new(f64::NAN, 0.2), Point2::new(0.4, 0.2)).is_some())),
    ]);
    let v = VertexId::from_index(3);
    let w = VertexId::from_index(4);
    let end = [(Some(v), Some(w)), (Some(w), Some(v)), (Some(v), Some(v)), (Some(w), Some(w)), (None, None)];
    let locations = end.map(|(a,b)| end_at(a, b, v).map_or(-1, |at_start| i32::from(at_start)));
    emit("end-at", locations);

    let n = EdgeId::from_index(7);
    let other = EdgeId::from_index(8);
    let range = Extent1d::from_min_max(0., 0.25);
    let mut events = [EndOn::Edge(n, 0.1), EndOn::Edge(n, 0.), EndOn::Edge(n, 0.25), EndOn::Edge(n, f64::NAN),
        EndOn::Edge(n, 0.5), EndOn::Edge(other, 0.1), EndOn::Vertex(v), EndOn::Vertex(w), EndOn::Elsewhere]
        .map(|at| u8::from(event_in_piece(at, n, v, Some(w), 1., range))).to_vec();
    events.push(u8::from(event_in_piece(EndOn::Vertex(w), n, v, Some(w), 1., Extent1d::from_min_max(0., 1.))));
    emit("side-event", events);

    let gap_boxes = [Extent2d::from_bounds(0., 0., 0.25, 0.5), Extent2d::from_bounds(0.75, 0.5, 1., 1.)];
    let present = slabs(&gap_boxes).iter().map(|item| u8::from(item.is_some())).collect::<Vec<_>>();
    emit("slab-gap", present);
    Ok(())
}

fn emit<T: Into<f64>>(name: &str, values: impl IntoIterator<Item = T>) {
    print!("{name}");
    for value in values {
        print!("\t{:.17e}", value.into());
    }
    println!();
}
