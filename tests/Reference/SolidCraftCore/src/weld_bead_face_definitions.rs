// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the native exact face label and the pinned record's sagitta boundary.

use serde_json::json;
use solidcore::{
    Kernel, Point3, SolidError,
    blend::weld_bead::beads_apart,
    boolean::api_brep::boolean_union,
    kernel::UpstreamFixes,
    primitive::api_primitives::create_box,
    surface::{
        procedural_blend::{BlendRef, chamfer::ChamferSize, convert::exact_to_record},
        surface::SurfaceKind,
    },
};

fn probe(key: &str, sagitta: f64) -> solidcore::Result<()> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let stock = create_box(&mut k, Point3::ZERO, 40., 20., 10.)?;
    let rib = create_box(&mut k, Point3::new(0., 0., 10.), 40., 3., 10.)?;
    let mut source = boolean_union(&mut k, stock, rib)?;
    let edge = source.edges().iter().find_map(|(id, edge)| {
        let curve = edge.curve.as_ref()?;
        let start = curve.evaluate_point(&k, edge.interval.min()).ok()?;
        let end = curve.evaluate_point(&k, edge.interval.max()).ok()?;
        let on_joint = |p: Point3| (p.y - 3.).abs() < 1e-8 && (p.z - 10.).abs() < 1e-8;
        (on_joint(start) && on_joint(end)).then_some(id)
    }).expect("L support joint");
    let beads = beads_apart(&mut k, &mut source, &[edge], &[ChamferSize::Distances([4., 4.])], sagitta, &[])?;
    let exact: Vec<_> = beads[0].faces().iter().filter_map(|(_, face)| face.surface.as_ref())
        .filter_map(|surface| match surface.procedural_blend() {
            Some(BlendRef::Exact { round, net }) => Some((surface, round, net)),
            _ => None,
        }).collect();
    let [(face, round, net)] = exact.as_slice() else { panic!("one classified face") };
    let serialized = match exact_to_record(&k, face) {
        Ok(_) => "ExactRecord",
        Err(SolidError::Unsupported { .. }) => "Unsupported",
        Err(_) => "Other",
    };
    let kind = match net.kind() {
        SurfaceKind::Plane(_) => "Plane",
        SurfaceKind::Cone(cone) if cone.is_cylinder() => "Cylinder",
        SurfaceKind::BSpline(_) => "BSpline",
        _ => "Other",
    };
    let result = json!({ "class": format!("{:?}", round.class()), "sagitta": round.sagitta(), "order": round.order(),
        "radius": round.radius(), "net": kind, "nativeRecord": serialized, "offsets": round.inputs().offsets });
    let observation = json!({ "sagitta": sagitta, "result": result });
    println!("record\t{key}\t{observation}");
    Ok(())
}

fn main() -> solidcore::Result<()> {
    probe("chord-label", 0.)?;
    probe("convex-label", 0.8)?;
    probe("concave-label", -0.5)?;
    probe("major-arc-label", 3.4)?;
    Ok(())
}
