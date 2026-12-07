// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures unit-density certified mass properties from mass/enclosure.rs.

use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::kernel::UpstreamFixes;
use solidcore::mass::enclosure::enclose_mass_properties;
use solidcore::math::Vec3;
use solidcore::primitive::api_primitives::{create_box, create_cone};
use solidcore::topology::brep::mirror::transform_matrix;
use solidcore::{Kernel, Point3};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (key, relative) in [("box", 1e-6), ("translated", 1e-6), ("rotated", 1e-6),
        ("frustum", 0.02), ("gapped", 0.02)] {
        let mut body = if key == "frustum" {
            create_cone(&mut k, Point3::ZERO, 2., 1., 2.)?
        } else {
            let origin = if key == "translated" { Point3::new(4., -5., 7.) } else { Point3::ZERO };
            create_box(&mut k, origin, 2., 3., 4.)?
        };
        if key == "rotated" {
            transform_matrix(&mut k, &mut body, &[
                [0.6, 0.8, 0., 0.], [-0.8, 0.6, 0., 0.], [0., 0., 1., 0.], [1.6, -0.2, 0., 1.],
            ], true)?;
        }
        if key == "gapped" {
            let top = body.faces().iter().find(|(_, face)| {
                face.surface.as_ref().is_some_and(|surface| {
                    surface.evaluate_point(&k, face.uv_domain.mid()).is_ok_and(|p| p.z == 4.)
                })
            }).expect("top face").0;
            let mut placement = Axis2Placement::default();
            placement.translate(Vec3::Z * 0.02);
            body.face_mut(top)?.surface.as_mut().expect("top support").transform(&k, &placement, None)?;
        }
        let result = enclose_mass_properties(&k, &mut body, relative)?;
        print!("{key}\t{relative:.17e}\t{}\t{:.17e}\t{:.17e}\t{:.17e}",
            u8::from(result.short.is_some()), result.centre.x, result.centre.y, result.centre.z);
        for bounds in [result.area, result.volume].into_iter().chain(result.centroid)
            .chain(result.inertia).chain(result.products) {
            print!("\t{:.17e}\t{:.17e}", bounds.lo, bounds.hi);
        }
        println!();
    }
    Ok(())
}
