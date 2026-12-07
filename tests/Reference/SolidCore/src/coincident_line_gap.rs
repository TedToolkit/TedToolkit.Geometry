// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{
    Kernel, Point3, Vec3,
    boolean::api_brep::boolean_union,
    boolean::merge::coincident_edges::certified_line_gap,
    curve::curve::Curve,
    mass::integrator::properties::brep_volume_default,
    primitive::{api_curves, api_primitives},
    sweep::api_brep::create_linear_sweep,
    topology::brep::validation::{CheckLevel, check_brep},
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    std::thread::Builder::new()
        .stack_size(32 * 1024 * 1024)
        .spawn(|| run().map_err(|error| error.to_string()))?
        .join()
        .map_err(|_| "the coincident line reference panicked")??;
    Ok(())
}

fn run() -> solidcore::Result<()> {
    let p = Point3::new;
    let line = |a, b| api_curves::create_line_segment(a, b).map(Curve::from);
    let r = 5.0_f64;
    // The three distances in boolean_api::relating_coincident_edges_needs_their_curves_within_tolerance.
    for (name, dent) in [("shallow", 1e-7), ("medium", 4e-5), ("deep", 1e-3)] {
        let alpha = (1.0 - dent / r).acos();
        let degrees = alpha.to_degrees();
        let y = 10.0 + 2.0 * r * alpha.sin();
        let center = p(10.0 - dent + r, 10.0 + r * alpha.sin(), 0.0);
        let arc = Curve::from(api_curves::create_arc(center, r, 180.0 - degrees, 180.0 + degrees)?);
        let chord = line(p(10.0, y, 0.0), p(10.0, 10.0, 0.0))?;
        let ia = arc.natural_interval();
        let il = chord.natural_interval();
        let gap = certified_line_gap(&chord, &il, &arc, &ia, false).unwrap();
        let flipped = certified_line_gap(&arc, &ia, &chord, &il, true).unwrap();
        println!("{name}\t{gap:.17e}\t{flipped:.17e}");
    }

    // The grazing and excessive-bulge unions from boolean_api.rs (#16640).
    for (name, bulge) in [("grazing-union", 0.0), ("medium-union", 4e-5), ("deep-union", 1e-3)] {
        let (center, radius, start, end, top) = if bulge == 0.0 {
            (p(5.003_150_514_408_299, 10.001_605_029_505_038, 0.0), 4.996_849_743_366_094,
                -0.018_403_879_031_201_775, 36.032_894_179_707_97, p(9.044, 12.941, 0.0))
        } else {
            let alpha = (1.0 - bulge / r).acos();
            let center = p(10.0 - r + bulge, 10.0 + r * alpha.sin(), 0.0);
            let end = 36.0_f64.to_radians();
            let top = p(center.x + r * end.cos(), center.y + r * end.sin(), 0.0);
            (center, r, -alpha.to_degrees(), 36.0, top)
        };
        let profile = [
            line(p(0.0, 0.0, 0.0), p(10.0, 0.0, 0.0))?,
            line(p(10.0, 0.0, 0.0), p(10.0, 10.0, 0.0))?,
            Curve::from(api_curves::create_arc(center, radius, start, end)?),
            line(top, p(0.0, top.y, 0.0))?,
            line(p(0.0, top.y, 0.0), p(0.0, 0.0, 0.0))?,
        ];
        let curves: Vec<_> = profile.iter().map(Some).collect();
        for swapped in [false, true] {
            let mut k = Kernel::default();
            let prism = create_linear_sweep(&mut k, &curves, Vec3::new(0.0, 0.0, 1.0), 10.0, true)?;
            let stock = api_primitives::create_box(&mut k, p(5.0, -5.0, 0.0), 5.0, 25.0, 10.0)?;
            let (a, b) = if swapped { (stock, prism) } else { (prism, stock) };
            let mut result = boolean_union(&mut k, a, b)?;
            let volume = brep_volume_default(&mut k, &mut result, 1e-9)?;
            let valid = check_brep(&mut k, &mut result, CheckLevel::Level2)?.is_valid();
            let key = if swapped { format!("{name}-swapped") } else { name.to_owned() };
            println!("{key}\t{volume:.17e}\t{}", u8::from(valid));
        }
    }
    Ok(())
}
