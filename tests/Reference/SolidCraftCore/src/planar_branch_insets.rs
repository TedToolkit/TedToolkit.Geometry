// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::boolean::api_brep::boolean_union;
use solidcore::kernel::UpstreamFixes;
use solidcore::mass::integrator::properties::{brep_area, brep_mass_properties_default};
use solidcore::offset::offset_executive::p2::{OffsetOptions, offset_brep_simple};
use solidcore::primitive::api_primitives::create_box;
use solidcore::topology::brep::mirror::transform_matrix;
use solidcore::topology::brep::validation::soundness;
use solidcore::{Kernel, Point3};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let cases: &[(&str, &[[f64; 5]])] = &[
        ("crossed", &[[16., 10., 3., 10., 5.]]),
        ("meeting", &[[16., 10., 4., 8., 5.]]),
        ("wide", &[[16., 10., 8., 8., 5.]]),
        ("low-wide", &[[16., 10., 8., 8., 0.5]]),
        ("mixed", &[[3., 10., 3., 10., 5.], [16., 10., 8., 8., 5.]]),
        ("two-wide", &[[6., 5., 8., 8., 5.], [24., 12., 8., 8., 3.]]),
        ("rotated-crossed", &[[16., 10., 3., 10., 5.]]),
        ("tilted-wide", &[[16., 10., 8., 8., 5.]]),
        ("tilted-crossed", &[[16., 10., 3., 10., 5.]]),
        ("positive-sliver", &[[16., 10., 4.000002, 8., 5.]]),
    ];
    for &(key, branches) in cases {
        let mut original = create_box(&mut k, Point3::ZERO, 40., 30., 20.)?;
        for &[x, y, width, depth, height] in branches {
            let boss = create_box(&mut k, Point3::new(x, y, 20.), width, depth, height)?;
            original = boolean_union(&mut k, original, boss)?;
        }
        if key == "rotated-crossed" {
            transform_matrix(&mut k, &mut original, &[
                [0.6, 0.8, 0., 0.], [-0.8, 0.6, 0., 0.], [0., 0., 1., 0.], [17., -8., 5., 1.],
            ], true)?;
        }
        if key.starts_with("tilted-") {
            transform_matrix(&mut k, &mut original, &[
                [0.6, 0.8, 0., 0.], [-0.48, 0.36, 0.8, 0.], [0.64, -0.48, 0.6, 0.], [17., -8., 5., 1.],
            ], true)?;
        }
        let options = OffsetOptions { distance: -2., extend_convex_edges: true, merge_results: true };
        match offset_brep_simple(&mut k, &mut original, options) {
            Ok(mut body) => {
                let measured = soundness(&mut k, &mut body)?;
                let area = brep_area(&k, &mut body, 1e-8)?;
                let volume = brep_mass_properties_default(&k, &mut body, 1e-8, 1., Point3::ZERO)?.properties.volume;
                println!("{key}\t{}\t{}\t{}\t{}\t{}\t{area:.17e}\t{volume:.17e}",
                    u8::from(measured.sound(true)), body.faces().len(), body.edges().len(), body.vertices().len(), body.regions().len());
            }
            Err(error) => {
                eprintln!("{key}: {error}");
                println!("{key}\t-1");
            }
        }
    }
    Ok(())
}
