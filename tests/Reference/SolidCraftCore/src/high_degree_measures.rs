// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises higher-degree rational charts in mass/enclosure.rs.

use solidcore::error::EntityRef;
use solidcore::kernel::UpstreamFixes;
use solidcore::mass::enclosure::{EnclosureStop, Quantity, VolumeEnclosure, enclose_face_area, enclose_quantity, enclose_volume, moment_centre};
use solidcore::math::{Point2, Vec3};
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::geom::Rectangle;
use solidcore::nurbs::math::CPoint;
use solidcore::nurbs::srf_basic::{Direction, Surface as NurbsSurface};
use solidcore::nurbs::srf_tool::p1::{extract_patch, insert_knot};
use solidcore::primitive::api_primitives::create_box;
use solidcore::topology::FaceId;
use solidcore::topology::face::p1::set_surface;
use solidcore::{Brep, Kernel, Point3};
use std::error::Error;

fn roof_base(k: &mut Kernel) -> solidcore::Result<(Brep, FaceId, Point3, Vec3, Vec3)> {
    let body = create_box(k, Point3::ZERO, 2., 3., 4.)?;
    let (id, face) = body.faces().iter().find(|(_, face)| {
        face.surface.as_ref().is_some_and(|surface| {
            surface.evaluate_point(k, face.uv_domain.mid()).is_ok_and(|point| point.z == 4.)
        })
    }).expect("top face");
    let domain = face.uv_domain;
    let (lo, hi) = (domain.min(), domain.max());
    let surface = face.surface.as_ref().expect("top support");
    let origin = surface.evaluate_point(k, lo)?;
    let u = surface.evaluate_point(k, Point2::new(hi.x, lo.y))? - origin;
    let v = surface.evaluate_point(k, Point2::new(lo.x, hi.y))? - origin;
    Ok((body, id, origin, u, v))
}

fn install_roof(k: &mut Kernel, mut body: Brep, id: FaceId, mut net: NurbsSurface, inset: bool) -> solidcore::Result<(Brep, FaceId)> {
    let domain = body.face_mut(id)?.uv_domain;
    if inset {
        let (lo, hi) = (domain.min(), domain.max());
        let u = |f| lo.x + (hi.x - lo.x) * f;
        let v = |f| lo.y + (hi.y - lo.y) * f;
        net = extract_patch(&net, Rectangle::new(u(0.125), u(0.875), v(0.25), v(0.75)))?;
    }
    let owner = body.owner_identity(EntityRef::Face(id));
    set_surface(k, &mut body, id, owner, BSplineSurface::from_nurb(net, false).into(), true)?;
    body.face_mut(id)?.uv_domain = domain;
    Ok((body, id))
}

fn roof(k: &mut Kernel, high: bool, split: bool, flat: bool) -> solidcore::Result<(Brep, FaceId)> {
    let (mut body, id, origin, u, v) = roof_base(k)?;
    let domain = body.face_mut(id)?.uv_domain;
    let (lo, hi) = (domain.min(), domain.max());
    let (p, q, amplitude, height_v) = if high { (17, 2, 272., 0.5) } else { (5, 4, 150., 1./6.) };
    let n = p as f64;
    let mut controls = Vec::new();
    // Multiply the polynomial roof by the linear homogeneous weight 1 + u/4.
    // The raised U term then has only two nonzero Bernstein coefficients.
    for i in 0..=p {
        let index = i as f64;
        let w = 1. + index / (4. * n);
        let x = (index / n + index * (index - 1.) / (4. * n * (n - 1.))) / w;
        let bump = if i == p - 2 { 2. / (n * (n - 1.)) }
            else if i == p - 1 { 1.25 / n } else { 0. };
        controls.push((0..=q).map(|j| {
            let h = if j == q / 2 && !flat { amplitude * bump * height_v / w } else { 0. };
            CPoint::weighted(origin + u * x + v * (j as f64 / q as f64) + Vec3::Z * h, w)
        }).collect());
    }
    let mut net = NurbsSurface::new(controls, p, q,
        [vec![lo.x; p + 1], vec![hi.x; p + 1]].concat(),
        [vec![lo.y; q + 1], vec![hi.y; q + 1]].concat())?;
    if split {
        net = insert_knot(&net, lo.x + 0.37 * (hi.x - lo.x), 1, Direction::U)?;
        net = insert_knot(&net, lo.y + 0.61 * (hi.y - lo.y), 1, Direction::V)?;
    }
    install_roof(k, body, id, net, false)
}

fn unclamped_roof(k: &mut Kernel, split: bool, flat: bool, inset: bool) -> solidcore::Result<(Brep, FaceId)> {
    let (mut body, id, origin, u, v) = roof_base(k)?;
    let domain = body.face_mut(id)?.uv_domain;
    let (lo, hi) = (domain.min(), domain.max());
    let uniform = |min, max| (-2..=3).map(|i| min + (i as f64) * (max - min)).collect();
    let bump = [-0.5, 0.5, -0.5];
    let controls = (0..3).map(|i| (0..3).map(|j| {
        let height = if flat { 0. } else { 12. * bump[i] * bump[j] };
        CPoint::weighted(origin + u * (i as f64 - 0.5) + v * (j as f64 - 0.5) + Vec3::Z * height, 1.)
    }).collect()).collect();
    let mut net = NurbsSurface::new(controls, 2, 2, uniform(lo.x, hi.x), uniform(lo.y, hi.y))?;
    if split {
        net = insert_knot(&net, lo.x + 0.37 * (hi.x - lo.x), 1, Direction::U)?;
    }
    install_roof(k, body, id, net, inset)
}

fn weight_dip_roof(k: &mut Kernel) -> solidcore::Result<(Brep, FaceId)> {
    let (mut body, id, origin, u, v) = roof_base(k)?;
    let domain = body.face_mut(id)?.uv_domain;
    let (lo, hi) = (domain.min(), domain.max());
    let a = 0.625;
    let delta = 1. - a;
    let d = a - 0.5;
    let minimum = 0.0625;
    // W = 1/16 + (u - 1/2)^2 + (v - 1/2)^2. The trim rectangle
    // includes its minimum and extends the positive input net on two sides.
    let i = |i: usize| i as f64 / 3.;
    let i2 = |i: usize| i as f64 * (i as f64 - 1.) / 6.;
    let square = |j| d * d + 2. * d * delta * i(j) + delta * delta * i2(j);
    let multiplied = |j| a * square(j) + delta * (d * d * i(j) + 2. * d * delta * i2(j)
        + if j == 3 { delta * delta } else { 0. });
    let controls = (0..4).map(|r| (0..4).map(|s| {
        let w = minimum + square(r) + square(s);
        let x = (a + delta * i(r)) * (minimum + square(s)) + multiplied(r);
        let y = (a + delta * i(s)) * (minimum + square(r)) + multiplied(s);
        CPoint::weighted(origin + u * (x / w) + v * (y / w), w)
    }).collect()).collect();
    let knots = |l, h| [vec![l + (h - l) * a; 4], vec![h; 4]].concat();
    let net = NurbsSurface::new(controls, 3, 3, knots(lo.x, hi.x), knots(lo.y, hi.y))?;
    install_roof(k, body, id, net, false)
}

fn emit(key: &str, width: f64, bounds: VolumeEnclosure) {
    let stop = match bounds.stop {
        EnclosureStop::Reached => 0,
        EnclosureStop::Floor => 1,
        EnclosureStop::Budget => 2,
        EnclosureStop::Exhausted => 3,
        EnclosureStop::Settled => unreachable!("a width request has no sign stop"),
    };
    println!("{key}\t{width:.17e}\t{:.17e}\t{:.17e}\t{stop}", bounds.lo, bounds.hi);
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let (mut body, face) = unclamped_roof(&mut k, false, true, true)?;
    emit("continued-planar-area", 0.02, enclose_face_area(&k, &mut body, &[face], 0.02)?);
    let (mut body, face) = weight_dip_roof(&mut k)?;
    emit("continued-weight-dip-area", 0.2, enclose_face_area(&k, &mut body, &[face], 0.2)?);
    for (key, high, split, width) in [
        ("quintic-volume", false, false, 0.3),
        ("quintic-knots-volume", false, true, 0.3),
        ("degree17-volume", true, false, 0.35),
    ] {
        let (mut body, _) = roof(&mut k, high, split, false)?;
        emit(key, width, enclose_volume(&k, &mut body, width)?);
    }
    let (mut body, face) = roof(&mut k, false, true, false)?;
    emit("quintic-area", 0.2, enclose_face_area(&k, &mut body, &[face], 0.2)?);
    let (mut body, face) = roof(&mut k, true, false, true)?;
    emit("degree17-planar-area", 1e-6, enclose_face_area(&k, &mut body, &[face], 1e-6)?);

    let (mut body, _) = roof(&mut k, true, false, false)?;
    let center = moment_centre(&k, &mut body)?;
    emit("degree17-moment-z", 0.65,
        enclose_quantity(&k, &mut body, Quantity::Moment { x: 0, y: 0, z: 1 }, 0.65)?);
    println!("degree17-center\t{:.17e}\t{:.17e}\t{:.17e}", center.x, center.y, center.z);
    for (key, split) in [("unclamped-volume", false), ("unclamped-knots-volume", true)] {
        let (mut body, _) = unclamped_roof(&mut k, split, false, false)?;
        emit(key, 0.25, enclose_volume(&k, &mut body, 0.25)?);
    }
    let (mut body, face) = unclamped_roof(&mut k, false, true, false)?;
    emit("unclamped-planar-area", 1e-6, enclose_face_area(&k, &mut body, &[face], 1e-6)?);

    let (mut body, _) = unclamped_roof(&mut k, true, false, false)?;
    let center = moment_centre(&k, &mut body)?;
    emit("unclamped-moment-z", 0.5,
        enclose_quantity(&k, &mut body, Quantity::Moment { x: 0, y: 0, z: 1 }, 0.5)?);
    println!("unclamped-center\t{:.17e}\t{:.17e}\t{:.17e}", center.x, center.y, center.z);
    Ok(())
}
