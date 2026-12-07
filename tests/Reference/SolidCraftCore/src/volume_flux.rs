// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the trimmed rational sweep and gap terms in mass/enclosure.rs.

use solidcore::error::EntityRef;
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::kernel::UpstreamFixes;
use solidcore::mass::enclosure::{EnclosureStop, enclose_volume};
use solidcore::math::{Point2, Vec3};
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::nurbs::math::CPoint;
use solidcore::nurbs::srf_basic::{Direction, Surface as NurbsSurface};
use solidcore::nurbs::srf_tool::p1::insert_knot;
use solidcore::primitive::api_primitives::{create_box, create_cone};
use solidcore::topology::brep::mirror::transform_matrix;
use solidcore::topology::face::p1::set_surface;
use solidcore::{Brep, Kernel, Point3};
use std::error::Error;

fn top_at_four(k: &Kernel, body: &Brep) -> solidcore::topology::FaceId {
    body.faces().iter().find(|(_, face)| {
        face.surface.as_ref().is_some_and(|surface| {
            surface.evaluate_point(k, face.uv_domain.mid()).is_ok_and(|p| p.z == 4.)
        })
    }).expect("top face").0
}

fn rational_roof(k: &mut Kernel, knots: bool) -> solidcore::Result<Brep> {
    let mut body = create_box(k, Point3::ZERO, 2., 3., 4.)?;
    let id = top_at_four(k, &body);
    let face = body.face(id)?;
    let domain = face.uv_domain;
    let (lo, hi) = (domain.min(), domain.max());
    let surface = face.surface.as_ref().expect("top support");
    let origin = surface.evaluate_point(k, lo)?;
    let u = surface.evaluate_point(k, Point2::new(hi.x, lo.y))? - origin;
    let v = surface.evaluate_point(k, Point2::new(lo.x, hi.y))? - origin;
    let mut controls = Vec::new();
    // z = 4 + 18u(1-u)v(1-v), with homogeneous weight 1+u/4.
    for (i, bump) in [0., 1./3., 5./12., 0.].into_iter().enumerate() {
        let i = i as f64;
        let w = 1. + i / 12.;
        let horizontal = (i / 3. + i * (i - 1.) / 24.) / w;
        controls.push((0..3).map(|j| {
            let h = if j == 1 { 9. * bump / w } else { 0. };
            CPoint::weighted(origin + u * horizontal + v * (j as f64 / 2.) + Vec3::Z * h, w)
        }).collect());
    }
    let mut net = NurbsSurface::new(controls, 3, 2,
        [vec![lo.x; 4], vec![hi.x; 4]].concat(), [vec![lo.y; 3], vec![hi.y; 3]].concat())?;
    if knots {
        net = insert_knot(&net, lo.x + 0.37 * (hi.x - lo.x), 1, Direction::U)?;
        net = insert_knot(&net, lo.y + 0.61 * (hi.y - lo.y), 1, Direction::V)?;
    }
    let owner = body.owner_identity(EntityRef::Face(id));
    set_surface(k, &mut body, id, owner, BSplineSurface::from_nurb(net, false).into(), true)?;
    body.face_mut(id)?.uv_domain = domain;
    Ok(body)
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (key, knots, tilted, reversed) in [
        ("rational-roof", false, false, false),
        ("rational-roof-knots", true, false, false),
        ("rational-roof-tilted", false, true, false),
        ("rational-roof-reversed", false, false, true),
        ("frustum", false, false, false),
        ("frustum-tilted", false, true, false),
    ] {
        let mut body = if key.starts_with("frustum") {
            create_cone(&mut k, Point3::ZERO, 2., 1., 2.)?
        } else {
            rational_roof(&mut k, knots)?
        };
        if tilted {
            transform_matrix(&mut k, &mut body, &[
                [0.6, 0.8, 0., 0.], [-0.48, 0.36, 0.8, 0.], [0.64, -0.48, 0.6, 0.], [17., -8., 5., 1.],
            ], true)?;
        }
        if reversed {
            let sides = body.faceuses().ids().collect::<Vec<_>>();
            for id in sides {
                let side = body.faceuse_mut(id)?;
                side.orientation = match side.orientation {
                    OrientType::Same => OrientType::Opposite,
                    _ => OrientType::Same,
                };
            }
        }
        let bounds = enclose_volume(&k, &mut body, 0.25)?;
        let sign = if bounds.lo > 0. { 1 } else if bounds.hi < 0. { -1 } else { 0 };
        println!("{key}\t{sign}\t{:.17e}\t{:.17e}", bounds.lo, bounds.hi);
    }
    for (key, target) in [
        ("width-box", 1e-8),
        ("width-roof-loose", 0.8),
        ("width-roof-tight", 0.12),
        ("width-gap-loose", 0.08),
        ("width-gap-floor", 0.015),
    ] {
        let mut body = if key.starts_with("width-roof") {
            rational_roof(&mut k, false)?
        } else {
            create_box(&mut k, Point3::ZERO, 2., 3., 4.)?
        };
        if key.starts_with("width-gap") {
            let id = top_at_four(&k, &body);
            let mut placement = Axis2Placement::default();
            placement.translate(Vec3::Z * 0.02);
            body.face_mut(id)?.surface.as_mut().expect("top support").transform(&k, &placement, None)?;
        }
        let bounds = enclose_volume(&k, &mut body, target)?;
        let stop = match bounds.stop {
            EnclosureStop::Reached => 0,
            EnclosureStop::Floor => 1,
            EnclosureStop::Budget => 2,
            EnclosureStop::Exhausted => 3,
            EnclosureStop::Settled => unreachable!("a width request has no sign stop"),
        };
        println!("{key}\t{target:.17e}\t{:.17e}\t{:.17e}\t{stop}\t{:.17e}\t{:.17e}",
            bounds.lo, bounds.hi, bounds.floor, bounds.least);
    }
    Ok(())
}
