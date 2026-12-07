// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::error::Result;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent2d::Extent2d;
use solidcore::geom::tol::xsect_tol_3d_from_zones;
use solidcore::geom::vector2d::Vec2;
use solidcore::math::{EFF_ZERO, EFF_ZERO_SQRT, Point3, Vec3};
use solidcore::nurbs::math::gamma;
use solidcore::surface::plane::Plane;
use solidcore::surface::surface::{Surface, p2::SurfaceKind};
use solidcore::Kernel;

const OP_STRIP: &str = "geometry-reference::planar_strip";

trait ClassObject: Copy {}
impl ClassObject for usize {}

trait IntersectorBrepP2<O> {
    fn face_edges(&self, face: O) -> Result<Vec<O>>;
    fn edge_interval(&self, edge: O) -> Option<Extent1d>;
    fn edge_curve(&self, edge: O) -> Option<Option<O>>;
    fn curve(&self, edge: O) -> Option<&FixtureCurve>;
    fn face_surface(&self, face: O) -> Option<Option<O>>;
    fn surface(&self, face: O) -> Option<&Surface>;
    fn tolerance(&self, object: O) -> f64;
}

fn object_zone_tol_3d<O>(_: &Kernel, brep: &impl IntersectorBrepP2<O>, object: Option<O>) -> Result<f64> {
    Ok(object.map_or(0., |id| brep.tolerance(id)))
}

struct FixtureCurve(Vec<Point3>);

impl FixtureCurve {
    fn evaluate_point(&self, _: &Kernel, t: f64) -> Result<Point3> {
        Ok(if t == 0. { self.0[0] } else { self.0[self.0.len() - 1] })
    }

    fn hull_points_over(&self, _: &Extent1d) -> Option<Vec<(Point3, f64)>> {
        Some(self.0.iter().map(|&point| (point, 0.)).collect())
    }
}

struct Fixture {
    surfaces: [Surface; 2],
    edges: Vec<FixtureCurve>,
    zones: [f64; 2],
}

impl IntersectorBrepP2<usize> for Fixture {
    fn face_edges(&self, face: usize) -> Result<Vec<usize>> {
        let first = 2 + face * 4;
        Ok((first..first + 4).collect())
    }
    fn edge_interval(&self, _: usize) -> Option<Extent1d> {
        Some(Extent1d::from_min_max(0., 1.))
    }
    fn edge_curve(&self, edge: usize) -> Option<Option<usize>> { Some(Some(edge)) }
    fn curve(&self, edge: usize) -> Option<&FixtureCurve> { self.edges.get(edge - 2) }
    fn face_surface(&self, face: usize) -> Option<Option<usize>> { Some(Some(face)) }
    fn surface(&self, face: usize) -> Option<&Surface> { self.surfaces.get(face) }
    fn tolerance(&self, object: usize) -> f64 {
        if object < 2 { 1e-5 } else { self.zones[(object - 2) / 4] }
    }
}

include!(concat!(env!("OUT_DIR"), "/planar_boolean_strips.rs"));

fn main() -> Result<()> {
    let k = Kernel::default();
    for (key, right_a, left_b, slope, bow, zone, reverse, shift) in [
        ("strip", 0.0001, -0.0001, 0.1, 0., 1e-5, false, 0.),
        ("exit", 1., -0.0001, 0.1, 0., 1e-5, false, 0.),
        ("touch", 0., 0., 0.1, 0., 1e-5, false, 0.),
        ("bowed", 0.0001, -0.0001, 0.1, 0.01, 1e-5, false, 0.),
        ("grown", 0.0001, -0.0001, 0.1, 0., 0.001, false, 0.),
        ("reversed", 0.0001, -0.0001, 0.1, 0., 1e-5, true, 0.),
        ("translated", 0.0001, -0.0001, 0.1, 0., 1e-5, false, 1e7),
        ("parallel", 0.0001, -0.0001, 1e-7, 0., 1e-5, false, 0.),
    ] {
        let origin = Point3::new(shift, shift, shift);
        let domain = Extent2d::from_bounds(-2., -2., 2., 2.);
        let plane = |m, rev| Surface::from(Plane::new(
            origin, Vec3::new(1., 0., m).unitize().expect("finite plane direction"), if rev { -Vec3::Y } else { Vec3::Y },
            Vec2::new(1., 1.), &domain,
        ));
        let mut edges = Vec::new();
        for (owner, (lo, hi, m)) in [(-2., right_a, 0.), (left_b, 2., slope)].into_iter().enumerate() {
            let p = |x, y| origin + Vec3::new(x, y, m * x);
            let corners = [p(lo, 0.), p(hi, 0.), p(hi, 2.), p(lo, 2.)];
            for i in 0..4 {
                let controls = if owner == 0 && i == 1 && bow != 0. {
                    vec![corners[1], p(hi + bow, 0.7), p(hi + bow, 1.3), corners[2]]
                } else {
                    vec![corners[i], corners[(i + 1) % 4]]
                };
                edges.push(FixtureCurve(controls));
            }
        }
        let mut fixture = Fixture { surfaces: [plane(0., false), plane(slope, reverse)], edges, zones: [zone, 1e-5] };
        println!("{key}\t{}", u8::from(crossing_inside_coincident_pair(&k, &mut fixture, 0, 1)?));
    }
    for (key, end, bow) in [
        ("band-line", 10., 0.), ("band-bowed", 10., 3e-5), ("band-short", 9.5, 0.),
        ("band-far-end", 10. - 1.9e-5, 0.),
    ] {
        let at = |x, y| Point3::new(x, y, 0.);
        let ends = [at(0., 1e-4), at(end, 1e-4)];
        let hull = [(ends[0], 0.), (at(5., 1e-4 + bow), 0.), (ends[1], 0.)];
        match band_offset(Point3::ZERO, Vec3::X, 10., ends, &hull, 1e-5, 2e-5) {
            Some((offset, slack)) => println!("{key}\t1\t{:.17e}\t{:.17e}\t{:.17e}\t{slack:.17e}", offset.x, offset.y, offset.z),
            None => println!("{key}\t0"),
        }
    }
    Ok(())
}
