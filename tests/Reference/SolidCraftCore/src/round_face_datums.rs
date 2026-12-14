// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{
    Brep, Kernel, Vec3,
    blend::fillet_executive::api::fillet_edges,
    blend::fillet_section::section::{GN_THUMBWEIGHT_EQUAL_AREA, GnSectionFsg},
    boolean::api_brep::boolean_union,
    geom::attribute::AttributeStore,
    kernel::UpstreamFixes,
    math::Point2,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface,
        b_spline_surface_n_lib::p2::EvaluateFlags, crv_basic::Curve as NurbCurve,
        math::{CPoint, NOW}, srf_basic::Surface as NurbSurface},
    primitive::api_primitives::create_cylinder,
    query::edge::closest_point,
    surface::{procedural_blend::{BlendDefinitionInput, ProceduralBlend, chamfer::{ChamferDefinition, ChamferSize}},
        surface::Surface as KernelSurface},
    topology::{api_files::read_brep_from_file, brep::p10::TopologyEnv, topology::NotifyRecords},
};
use solidcore_ops::{Body, Error as OpsError, datum, face_surface::FaceSurface, session};
use solidcore_record::{
    brep::{Brep as Record, Region, Shell, Surface, VERSION, Vertex, blend::BlendDefinition, envelope},
    native,
};
use std::error::Error;

const ARCHIVE: &[u8] = include_bytes!(
    "../../../../externals/solidcraft/solidcore/crates/solidcore-kernel/tests/data/curved_strip_join_kept.smb"
);

fn row(key: &str, data: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in data {
        print!("\t{value:.17e}");
    }
    println!();
}

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "round face datum capture panicked")??;
    Ok(())
}

fn capture() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut kernel = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let base = create_cylinder(&mut kernel, Vec3::new(0., 0., -10.), 5., 10.)?;
    let boss = create_cylinder(&mut kernel, Vec3::new(1.5, 0., 0.), 1.2, 10.)?;
    let mut part = boolean_union(&mut kernel, base, boss)?;
    let mut rim = Vec::new();
    for edge in part.edges().ids() {
        if closest_point(&kernel, &part, edge, Vec3::new(1.5, 1.2, 0.))?
            .is_some_and(|point| point.distance < 1e-6)
        {
            rim.push(edge);
        }
    }
    assert_eq!(rim.len(), 1);
    fillet_edges(&mut kernel, &mut part, &rim, 1.2, 1, 1, 1.0)?;
    part.refresh_cached_topology();
    let (round, _) = Body::from_kernel(part).to_record()?;
    exact_round(&round)?;

    let seed = Brep::new();
    let mut attributes = AttributeStore::new();
    let mut records = NotifyRecords::new();
    let mut environment = TopologyEnv {
        all_attributes: &[], attributes: &mut attributes, records: &mut records,
        key_of: &|entity| seed.owner_identity(entity), next_key: 1 << 50,
    };
    let mut part = read_brep_from_file(&mut kernel, Some(ARCHIVE.to_vec()), false, false, &mut environment)?;
    part.refresh_cached_topology();
    let body = Body::from_kernel(part);
    let (procedural, order) = body.to_record()?;
    let index = locate(&procedural, |definition| matches!(definition, BlendDefinition::Procedural(_)));
    let source = body.kernel();
    let surface = source.face(order.faces[index])?.surface.as_ref().ok_or("missing archived round surface")?;
    procedural_round(&procedural, index, &kernel, surface)?;
    moving_blend_jets(&kernel)?;
    wire_versions()?;
    Ok(())
}

fn wire_versions() -> Result<(), Box<dyn Error>> {
    let saved = native::Saved {
        solid: Record {
            version: VERSION, tolerance: 1e-5, faces: vec![], edges: vec![],
            regions: vec![Region { shells: vec![0], void: false }],
            shells: vec![Shell::Vertex { vertex: 0 }],
            vertices: vec![Vertex { point: [2., 3., 4.], tolerance: 1e-7 }],
        },
        metadata: envelope::Metadata {
            version: envelope::VERSION, color: None, paint: None, boundaries: None,
            face_sources: None, history: None, preserve_boundaries: true,
        },
        runtime: native::Runtime { size: 0., coarse_missing: None },
    };
    let current = native::encode(&saved)?;
    let version = native::decode(&current)?.solid.version;
    let mut future = serde_json::to_value(&saved)?;
    let future_version = version + 1;
    future["solid"]["version"] = future_version.into();
    let mut invalid = native::MAGIC.to_vec();
    native::write_value(&future, &mut invalid)?;
    assert!(native::decode(&invalid).is_err());
    for (key, bytes) in [("current-wire", current), ("future-wire", invalid)] {
        let hex = bytes.iter().map(|byte| format!("{byte:02x}")).collect::<String>();
        println!("record\t{key}\t{}", serde_json::to_string(&hex)?);
    }
    row("wire-versions", [f64::from(version), f64::from(future_version)]);
    Ok(())
}

fn locate(record: &Record, predicate: impl Fn(&BlendDefinition) -> bool) -> usize {
    record.faces.iter().position(|face| match &face.surface {
        Surface::Blend { definition } => predicate(definition),
        _ => false,
    }).expect("the expected blend face")
}

fn exact_round(record: &Record) -> Result<(), Box<dyn Error>> {
    let index = locate(record, |definition| matches!(definition, BlendDefinition::ExactRound(_)));
    println!("record\texact\t{}", serde_json::to_string(record)?);
    row("exact-index", [index as f64]);
    let datum::Analytic::Torus { centre, axis, major, minor } = datum::face_analytic(record, index)? else {
        return Err("the circular round did not supply a torus".into());
    };
    row("exact-torus", centre.into_iter().chain(axis).chain([major, minor]));
    let line = datum::face_axis(record, index)?;
    row("exact-axis", line.origin.into_iter().chain(line.direction));
    row("exact-center", datum::face_centre(record, index)?);
    for (key, target) in [("exact-outside", [5.5, 0., 2.]), ("exact-behind-trim", [3.1, 0.3, 2.4])] {
        let (foot, normal) = datum::face_foot_and_normal(record, index, target)?;
        row(key, target.into_iter().chain(foot).chain(normal));
    }
    let mid_tube = [centre[0] + major, centre[1], centre[2]];
    assert!(matches!(datum::face_foot_and_normal(record, index, mid_tube),
        Err(OpsError::Datum(datum::DatumRefusal::PointOnAxis))));
    row("exact-tube-center", mid_tube);
    Ok(())
}

fn procedural_round(record: &Record, index: usize, kernel: &Kernel, surface: &KernelSurface) -> Result<(), Box<dyn Error>> {
    let face = FaceSurface::of(record, index)?;
    println!("record\tprocedural\t{}", serde_json::to_string(record)?);
    row("procedural-index", [index as f64]);
    assert!(matches!(datum::face_analytic(record, index),
        Err(OpsError::Datum(datum::DatumRefusal::NotAnalytic { face: Some(i) })) if i == index));
    let [[u0, u1], [v0, v1]] = face.domain();
    for (key, u, v, offset) in [
        ("procedural-middle", 0.5, 0.5, 0.04),
        ("procedural-first", 0.32, 0.26, -0.02),
        ("procedural-last", 0.74, 0.63, 0.06),
    ] {
        let uv = [u0 + u * (u1 - u0), v0 + v * (v1 - v0)];
        let point = face.point(uv)?;
        let normal = face.normal(uv)?;
        let target = core::array::from_fn(|i| point[i] + offset * normal[i]);
        let closest = face.closest_point_from_middle(target)?;
        let (foot, normal) = datum::face_foot_and_normal(record, index, target)?;
        row(key, target.into_iter().chain(foot).chain(normal).chain(closest.uv).chain([closest.distance]));
        let jet = surface.evaluate(kernel, Point2::new(uv[0], uv[1]), 2, 2, EvaluateFlags::default())?;
        jet_row(&format!("{key}-jet"), uv, &jet);
    }
    Ok(())
}

fn jet_row(key: &str, uv: [f64; 2], jet: &[Vec<Vec3>]) {
    row(key, uv.into_iter().chain([jet[0][0], jet[1][0], jet[0][1], jet[2][0], jet[1][1], jet[0][2]]
        .into_iter().flat_map(|v| [v.x, v.y, v.z])));
}

// The moving graph fixture also appears in the historical first-partial replay.
fn moving_blend_jets(kernel: &Kernel) -> Result<(), Box<dyn Error>> {
    let graph = (0..=2).map(|i| (0..=2).map(|j| {
        let x = f64::from(i);
        let y = 2. * f64::from(j);
        let z = if i == 2 { 0.8 } else { 0. } + 0.035 * x * y + if j == 2 { 0.16 } else { 0. };
        CPoint::new(x, y, z, NOW)
    }).collect()).collect();
    let first = KernelSurface::from(BSplineSurface::from_nurb(NurbSurface::new(graph, 2, 2,
        vec![0., 0., 0., 2., 2., 2.], vec![0., 0., 0., 4., 4., 4.])?, false));
    let wall = [0., 4.].into_iter().map(|y| {
        let x = 0.35 + 0.12 * y;
        vec![CPoint::new(x, y, -1., NOW), CPoint::new(x, y, 4., NOW)]
    }).collect();
    let second = KernelSurface::from(BSplineSurface::from_nurb(NurbSurface::new(wall, 1, 1,
        vec![0., 0., 4., 4.], vec![-1., -1., 4., 4.])?, false));
    let leader = BSplineCurve::from_nurb(NurbCurve::new(vec![CPoint::new(0.75, 0.4, 0.62, NOW),
        CPoint::new(1.1, 2.1, 0.75, NOW), CPoint::new(1.18, 3.5, 0.84, NOW)],
        2, vec![0., 0., 0., 1., 1., 1.])?, 3, false);
    let first_seed = BSplineCurve::create_line_segment(3, Vec3::new(0.95, 0.4, 0.), Vec3::new(1.3, 3.5, 0.))?;
    let second_seed = BSplineCurve::create_line_segment(3, Vec3::new(0.45, 0.62, 0.), Vec3::new(3.55, 0.84, 0.))?;
    let form = BSplineSurface::create_bilinear_surface(Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y)?;
    let law = BSplineCurve::from_nurb(NurbCurve::new(vec![CPoint::new(0.32, 0., 0., 1.),
        CPoint::new(0.53 * 0.8, 0., 0., 0.8), CPoint::new(0.43, 0., 0., 1.)],
        2, vec![0., 0., 0., 1., 1., 1.])?, 3, false);
    let kink = BSplineCurve::from_nurb(NurbCurve::new(vec![CPoint::new(0.32, 0., 0., NOW),
        CPoint::new(0.53, 0., 0., NOW), CPoint::new(0.43, 0., 0., NOW)],
        1, vec![0., 0., 0.5, 1., 1.])?, 3, false);
    let chamfer = ChamferDefinition::new(ChamferSize::Distances([0.61, 0.47]), std::f64::consts::FRAC_PI_3)?;
    let observe = |name: &str, order, law, size: Option<ChamferDefinition>, thumbweight| -> Result<(), Box<dyn Error>> {
        let offsets = size.map_or(Ok([0.4, 0.4]), |size| size.offsets())?;
        let input = BlendDefinitionInput {
            supports: [&first, &second], sides: [1., 1.], offsets, law, order, thumbweight,
            leader: &leader, seeds: [&first_seed, &second_seed], bound: 0.001, chamfer: size,
        };
        let blend = ProceduralBlend::create(kernel, &form, &input, |n, w| GnSectionFsg::is_valid(n as usize, w))?;
        let stations = if name == "law-knot" { [(0.5, 0.41, true), (0.5, 0.41, false)] }
            else { [(0.42, 0.41, false), (0.71, 0.68, false)] };
        for (i, (s, t, before)) in stations.into_iter().enumerate() {
            let jet = blend.evaluate_definition_sided(kernel, s, t, 2, 2, before)?;
            jet_row(&format!("moving-{name}-{i}"), [s, t], &jet);
        }
        Ok(())
    };
    for (name, order, law, size) in [("constant", 1, None, None), ("law", 1, Some(&law), None),
        ("law-knot", 1, Some(&kink), None), ("chamfer", 0, None, Some(chamfer))] {
        observe(name, order, law, size, 0.3)?;
    }
    for order in 2..=4 {
        observe(&format!("g{order}-fixed"), order, None, None, 0.3)?;
        observe(&format!("g{order}-equal-area"), order, None, None, GN_THUMBWEIGHT_EQUAL_AREA)?;
    }
    Ok(())
}
