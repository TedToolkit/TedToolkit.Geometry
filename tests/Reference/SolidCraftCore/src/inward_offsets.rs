// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::kernel::UpstreamFixes;
use solidcore::offset::offset_executive::p2::{OffsetOptions, offset_brep_simple};
use solidcore::primitive::api_primitives::{create_box, create_cylinder, create_sphere};
use solidcore::topology::brep::{p2::is_manifold_solid, validation::soundness};
use solidcore::{Brep, Kernel, Point3};
use std::error::Error;

const SPHERE_ORIGIN: Point3 = Point3::new(3.0, -4.0, 5.0);

fn main() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (kind, distances) in [("sphere", [-9.9, -10.0, -10.1]), ("box", [-4.9, -5.0, -6.0]),
        ("thin-box", [-2.9, -3.0, -3.1]), ("short-cylinder", [-2.9, -3.0, -3.1]),
        ("tall-cylinder", [-3.9, -4.0, -4.1])] {
        for (stage, distance) in ["before", "at", "past"].into_iter().zip(distances) {
            let original = match kind {
                "sphere" => create_sphere(&mut k, SPHERE_ORIGIN, 10.0)?,
                "box" => create_box(&mut k, Point3::ZERO, 10.0, 10.0, 10.0)?,
                "thin-box" => create_box(&mut k, Point3::ZERO, 12.0, 8.0, 6.0)?,
                "short-cylinder" => create_cylinder(&mut k, Point3::ZERO, 4.0, 6.0)?,
                _ => create_cylinder(&mut k, Point3::ZERO, 4.0, 12.0)?,
            };
            measure(&mut k, &format!("{kind}-{stage}"), original, distance, true)?;
        }
    }
    for (key, lengths, distance) in [
        ("thin-box-second-at", [12., 8., 6.], -4.),
        ("thin-box-second-past", [12., 8., 6.], -5.),
        ("thin-box-all-at", [12., 8., 6.], -6.),
        ("thin-box-all-past", [12., 8., 6.], -7.),
        ("two-short-box-at", [10., 6., 6.], -3.),
        ("two-short-box-past", [10., 6., 6.], -3.1),
        ("two-long-box-at", [10., 10., 6.], -3.),
        ("two-long-box-past", [10., 10., 6.], -3.1),
    ] {
        let [x, y, z] = lengths;
        let original = create_box(&mut k, Point3::new(3., -4., 5.), x, y, z)?;
        measure(&mut k, key, original, distance, true)?;
    }
    let tiny_sphere = create_sphere(&mut k, SPHERE_ORIGIN, 10.)?;
    measure(&mut k, "sphere-within-tolerance", tiny_sphere, -9.999999, true)?;
    let tolerance = 1.0 / 1024.0;
    for (key, radius) in [("sphere-below-tolerance", tolerance / 2.0),
        ("sphere-at-tolerance", tolerance), ("sphere-above-tolerance", 2.0 * tolerance)] {
        let mut original = create_sphere(&mut k, Point3::ZERO, 1.0)?;
        original.set_tolerance(tolerance);
        measure(&mut k, key, original, radius - 1.0, true)?;
    }
    for (key, radius) in [("sphere-below-creation-tolerance", tolerance / 2.0), ("sphere-at-creation-tolerance", tolerance)] {
        let mut original = create_sphere(&mut k, Point3::ZERO, 1.0)?;
        original.set_tolerance(10.0 * tolerance);
        measure(&mut k, key, original, radius - 1.0, true)?;
    }
    let narrow = create_box(&mut k, Point3::ZERO, 12.0, 8.0, 6.0)?;
    measure(&mut k, "thin-box-positive-sliver", narrow, -2.999999, true)?;

    let mut defaults = Kernel::default();
    let center = create_sphere(&mut defaults, Point3::ZERO, 10.0)?;
    measure(&mut defaults, "sphere-center-unextended", center, -10.0, false)?;

    solidcore_ops::session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let body = solidcore_ops::make_sphere([3., -4., 5.], 10.0)?;
    let status = match solidcore_ops::offset::offset_solid(&body, -10.0, false) {
        Ok(()) => 1,
        Err(solidcore_ops::Error::Empty) => 0,
        Err(error) => { eprintln!("portable sphere: {error}"); -1 }
    };
    let (record, _) = body.to_record()?;
    println!("sphere-portable-at\t{status}\t{}", record.faces.len());
    Ok(())
}

fn measure(k: &mut Kernel, key: &str, mut input: Brep, distance: f64, extend: bool) -> Result<(), Box<dyn Error>> {
    let options = OffsetOptions { distance, extend_convex_edges: extend, merge_results: true };
    match offset_brep_simple(k, &mut input, options) {
        Ok(mut output) => {
            let faces = output.faces().len();
            let check = soundness(k, &mut output);
            let verdict = check.map_or(-1, |report| i32::from(report.sound(true)));
            println!("{key}\t{}\t{faces}\t{}\t{}\t{}\t{}\t{:.17e}\t{verdict}",
                u8::from(faces != 0), output.edges().len(), output.vertices().len(), output.regions().len(),
                u8::from(is_manifold_solid(&output)?), output.tolerance());
        }
        Err(error) => {
            eprintln!("{key}: {error}");
            println!("{key}\t-1");
        }
    }
    Ok(())
}
