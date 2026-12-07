// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures placement on an L-shaped B-rep and toe limits at the two trimmed faces.

use serde_json::json;
use solidcore::{
    Kernel, Point3,
    blend::{fillet_executive::NoRoomReason, weld_bead::beads_apart},
    boolean::api_brep::boolean_union,
    error::{Reason, blend::BlendFailure},
    kernel::UpstreamFixes,
    mass::integrator::properties::{brep_area, brep_mass_properties_default},
    primitive::api_primitives::create_box,
    surface::procedural_blend::chamfer::ChamferSize,
    topology::brep::validation::soundness,
};

fn probe(key: &str, legs: [f64; 2], sagitta: f64, floor_first: bool) -> solidcore::Result<()> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let stock = create_box(&mut k, Point3::ZERO, 40., 20., 10.)?;
    let rib = create_box(&mut k, Point3::new(0., 0., 10.), 40., 3., 10.)?;
    let mut part = boolean_union(&mut k, stock, rib)?;
    let near = |x: f64, at: f64| (x - at).abs() < 1e-8;
    let edge = part.edges().iter().find_map(|(id, e)| {
        let curve = e.curve.as_ref()?;
        let a = curve.evaluate_point(&k, e.interval.min()).ok()?;
        let b = curve.evaluate_point(&k, e.interval.max()).ok()?;
        (near(a.y, 3.) && near(b.y, 3.) && near(a.z, 10.) && near(b.z, 10.) && (a.x - b.x).abs() > 1e-8).then_some(id)
    }).expect("the welded concave edge");
    let locate = |is_floor: bool| {
        part.faces().iter().find_map(|(id, face)| {
            let surface = face.surface.as_ref()?;
            let center = surface.evaluate_point(&k, face.uv_domain.mid()).ok()?;
            let matches = if is_floor { near(center.z, 10.) && center.y > 3. } else { near(center.y, 3.) && center.z > 10. };
            matches.then_some(id)
        }).expect("planar weld support")
    };
    let floor = locate(true);
    let wall = locate(false);
    let supports = if floor_first { [floor, wall] } else { [wall, floor] };
    let before = [part.edges().iter().count(), part.faces().iter().count()];
    let result = match beads_apart(&mut k, &mut part, &[edge], &[ChamferSize::Distances(legs)], sagitta, &[Some(supports)]) {
        Ok(mut beads) => {
            assert_eq!(beads.len(), 1);
            let bead = beads.first_mut().unwrap();
            let closed = soundness(&mut k, bead)?.sound(true);
            let volume = brep_mass_properties_default(&k, bead, 1e-8, 1., Point3::ZERO)?.properties.volume;
            let area = brep_area(&k, bead, 1e-8)?;
            json!({ "closed": closed, "volume": volume, "area": area })
        }
        Err(error) => {
            let refusal = match error.failure().map(|failure| &failure.reason) {
                Some(Reason::Blend(BlendFailure::NoRoom(NoRoomReason::LegPastFace))) => "LegPastFace",
                Some(Reason::Blend(BlendFailure::NoRoom(NoRoomReason::BeadCutsFace))) => "Section",
                _ => "Other",
            };
            json!({ "refusal": refusal, "fit": error.fit().map(|fit| fit.size) })
        }
    };
    let after = [part.edges().iter().count(), part.faces().iter().count()];
    let observation = json!({ "legs": legs, "sagitta": sagitta, "floorFirst": floor_first, "sourceUnchanged": before == after, "result": result });
    println!("record\t{key}\t{observation}");
    Ok(())
}

fn main() -> solidcore::Result<()> {
    probe("unequal-legs-floor-first", [3., 5.], 0.8, true)?;
    probe("unequal-legs-wall-first", [3., 5.], 0.8, false)?;
    probe("concave-fitted-legs", [3., 5.], -0.5, true)?;
    probe("leg-past-floor", [19., 5.], 0., true)?;
    probe("leg-past-wall", [11., 4.], 0., false)?;
    probe("toe-fails-before-sagitta", [20., 3.], -11., true)?;
    probe("legal-legs-sagitta-refused", [4., 4.], -3., true)?;
    Ok(())
}
