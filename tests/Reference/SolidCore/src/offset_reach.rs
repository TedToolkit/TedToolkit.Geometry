// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the public reach query and the narrowing-side regression from offset/offset_executive/reach.rs.

use solidcore::{Brep, Kernel, Vec3};
use solidcore::geom::extent2d::Extent2d;
use solidcore::math::Point2;
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::{math::{CPoint, NOW}, srf_basic};
use solidcore::offset::offset_executive::reach::extension_reach;
use solidcore::primitive::api_primitives::{create_box, create_cylinder, create_plane};
use solidcore::surface::{extend::Continuity, side::BoxSide, surface::Surface};
use solidcore::topology::{brep::mirror::transform_matrix, face::p2 as face};
use std::error::Error;

pub(crate) fn main() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    let cube = create_box(&mut kernel, Vec3::ZERO, 1., 2., 3.)?;
    observe_reach(&mut kernel, cube, "box")?;
    let mut shear = create_box(&mut kernel, Vec3::ZERO, 1., 2., 3.)?;
    transform_matrix(&mut kernel, &mut shear, &[
        [1., 0.2, 0.55, 0.], [0., 1., -0.17, 0.], [0., 0., 1., 0.], [0., 0., 0., 1.],
    ], false)?;
    observe_reach(&mut kernel, shear, "shear")?;
    let cylinder = create_cylinder(&mut kernel, Vec3::ZERO, 2., 4.)?;
    observe_reach(&mut kernel, cylinder, "cylinder")?;
    let plane = create_plane(&mut kernel, Vec3::ZERO, 3., 4.)?;
    observe_reach(&mut kernel, plane, "sheet")?;

    observe_extension(&kernel, "constant", 0.5, [
        Vec3::ZERO, Vec3::new(0., 4., 0.), Vec3::new(3., 0., 0.), Vec3::new(3., 4., 0.),
    ])?;
    observe_extension(&kernel, "narrowing", 11.24, [
        Vec3::new(20., 4., 30.), Vec3::new(20., 50., 30.), Vec3::new(30., 20., 10.), Vec3::new(30., 40., 10.),
    ])?;
    local::observe(&mut kernel)?;
    Ok(())
}

#[path = "offset_reach_local.rs"]
mod local;

fn observe_reach(kernel: &mut Kernel, mut body: Brep, name: &str) -> Result<(), Box<dyn Error>> {
    let (record, order) = solidcore_convert::brep::to_record(kernel, &mut body)?;
    println!("{name}-record\t{}", serde_json::to_string(&record)?);
    print!("{name}");
    for &id in &order.faces {
        let outward = face::outer_faceuse(&body, id)?.ok_or("missing outward face use")?;
        let inner = body.faceuse(outward)?.mate.ok_or("missing face-use mate")?;
        let opposite = body.faceuse(outward)?.orientation == solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType::Opposite;
        print!("\t{}", u8::from(opposite));
        for (side, distance, fixed) in [(outward, 0.25, &[][..]), (outward, -0.25, &[][..]), (inner, 0.25, &[][..]),
            (outward, 0.25, &order.faces[..]), (outward, 0.25, &order.faces[..1])] {
            let reach = extension_reach(kernel, &mut body, side, distance, fixed, 1e-3)?.unwrap_or(-1.);
            print!("\t{reach:.17e}");
        }
    }
    println!();
    Ok(())
}

fn observe_extension(kernel: &Kernel, name: &str, margin: f64, points: [Vec3; 4]) -> Result<(), Box<dyn Error>> {
    let control = |p: Vec3| CPoint::new(p.x, p.y, p.z, NOW);
    let [a, b, c, d] = points.map(control);
    let net = srf_basic::Surface::new(vec![vec![a, b], vec![c, d]], 1, 1, vec![0., 0., 1., 1.], vec![0., 0., 1., 1.])?;
    let surface = Surface::from(BSplineSurface::from_nurb(net, false));
    let domain = surface.natural_uv_domain_with_nurb(kernel)?;
    let extend = |distance| surface.extended_sides_keeping_parameters(kernel, &BoxSide::ALL, Continuity::Ruled, distance);
    let first = extend(margin)?.surface;
    // These bilinear fixtures have parallel generators along each side. Their extreme
    // row displacements therefore equal the projections used by shortest_across.
    let shortest = shortest_bilinear_width(kernel, &first, domain)?;
    let result = if shortest < margin * (1. - 1e-9) { extend(margin * margin / shortest)?.surface } else { first };
    let after = shortest_bilinear_width(kernel, &result, domain)?;
    let bounds = result.natural_uv_domain_with_nurb(kernel)?;
    println!("{name}\t{shortest:.17e}\t{after:.17e}\t{}\t{}\t{}\t{}", bounds.min().x, bounds.min().y, bounds.max().x, bounds.max().y);
    Ok(())
}

fn shortest_bilinear_width(kernel: &Kernel, grown: &Surface, original: Extent2d) -> solidcore::Result<f64> {
    let final_bounds = grown.natural_uv_domain_with_nurb(kernel)?;
    let mut shortest = f64::INFINITY;
    for side in BoxSide::ALL {
        let (near, far) = (side.at(&original), side.at(&final_bounds));
        let stations = if side.is_u() { [original.min().y, original.max().y] } else { [original.min().x, original.max().x] };
        for station in stations {
            let uv = |at| if side.is_u() { Point2::new(at, station) } else { Point2::new(station, at) };
            let span = grown.evaluate_point(kernel, uv(far))? - grown.evaluate_point(kernel, uv(near))?;
            shortest = shortest.min(span.length());
        }
    }
    Ok(shortest)
}
