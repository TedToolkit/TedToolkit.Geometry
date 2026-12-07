// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures spatial solid measurements of SolidCore's exact planar weld sweep.

use serde_json::{Value, json};
use solidcore::{
    Kernel, Point3,
    blend::weld_bead::beads_apart,
    boolean::api_brep::boolean_union,
    kernel::UpstreamFixes,
    mass::integrator::properties::{brep_area, brep_mass_properties_default},
    primitive::api_primitives::create_box,
    surface::procedural_blend::{bead::BeadSpan, chamfer::ChamferSize},
    topology::brep::validation::soundness,
};

fn one(k: &mut Kernel, x: f64, length: f64, legs: [f64; 2], sagitta: f64) -> solidcore::Result<Value> {
    let stock = create_box(k, Point3::new(x, 0., 0.), length, 20., 10.)?;
    let rib = create_box(k, Point3::new(x, 0., 10.), length, 3., 10.)?;
    let mut part = boolean_union(k, stock, rib)?;
    let near = |x: f64, at: f64| (x - at).abs() < 1e-8;
    let edge = part.edges().iter().find_map(|(id, e)| {
        let curve = e.curve.as_ref()?;
        let a = curve.evaluate_point(k, e.interval.min()).ok()?;
        let b = curve.evaluate_point(k, e.interval.max()).ok()?;
        (near(a.y, 3.) && near(b.y, 3.) && near(a.z, 10.) && near(b.z, 10.) && (a.x - b.x).abs() > 1e-8).then_some(id)
    }).expect("the L support's inside straight edge");
    let locate = |is_floor: bool| {
        part.faces().iter().find_map(|(id, face)| {
            let surface = face.surface.as_ref()?;
            let center = surface.evaluate_point(k, face.uv_domain.mid()).ok()?;
            let matches = if is_floor { near(center.z, 10.) && center.y > 3. } else { near(center.y, 3.) && center.z > 10. };
            matches.then_some(id)
        }).expect("planar weld support")
    };
    let ordered = [locate(true), locate(false)];
    let mut beads = beads_apart(k, &mut part, &[edge], &[ChamferSize::Distances(legs)], sagitta, &[Some(ordered)])?;
    assert_eq!(beads.len(), 1);
    let bead = beads.first_mut().unwrap();
    let closed = soundness(k, bead)?.sound(true);
    let volume = brep_mass_properties_default(k, bead, 1e-8, 1., Point3::ZERO)?.properties.volume;
    let area = brep_area(k, bead, 1e-8)?;
    Ok(json!({ "closed": closed, "area": area, "volume": volume, "faces": bead.faces().iter().count() }))
}

fn sample(key: &str, legs: [f64; 2], sagitta: f64, spans: &[(f64, f64)]) {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    // Exercise the exact sweep separately for the support interval of every normalized span.
    let spans_to_build = if spans.is_empty() { Some(vec![BeadSpan::WHOLE]) } else { BeadSpan::along(spans).ok() };
    let result = if let Some(normalized) = spans_to_build {
        let shape = normalized.iter().map(|span| one(&mut k, 40. * span.from, 40. * span.share(), legs, sagitta))
            .collect::<solidcore::Result<Vec<_>>>();
        match shape {
            Ok(beads) => json!({ "beads": beads }),
            Err(error) => json!({ "refusal": error.to_string(), "fit": error.fit().map(|fit| fit.size) }),
        }
    } else {
        json!({ "refusal": "spans" })
    };
    let observation = json!({ "start": [0., 3., 10.], "end": [40., 3., 10.], "support1": [0., 1., 0.],
        "support2": [0., 0., 1.], "legs": legs, "sagitta": sagitta, "spans": spans, "result": result });
    println!("record\t{key}\t{observation}");
}

fn main() {
    sample("flat-asymmetric-weld", [3., 5.], 0., &[]);
    sample("convex-weld", [3., 5.], 0.85, &[]);
    sample("concave-weld", [3., 5.], -0.5, &[]);
    sample("overhanging-weld-face", [4., 4.], 3.4, &[]);
    sample("two-disjoint-spans", [3., 5.], 0.85, &[(0.1, 0.25), (0.6, 0.83)]);
    sample("touching-spans-merged", [3., 5.], 0., &[(0.1, 0.25), (0.25, 0.4)]);
    sample("overlapping-spans", [3., 5.], 0., &[(0.1, 0.3), (0.25, 0.4)]);
    sample("sagitta-past-limit", [4., 4.], -3., &[]);
}
