// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{
    Brep, Kernel, Vec3,
    boolean::api_brep::boolean,
    eval::{Frame, Surface as EvalSurface},
    geom::{a_object::BooleanOperation, attribute::AttributeStore},
    geom::tol::USE_DEFAULT,
    kernel::UpstreamFixes,
    mass::integrator::properties::{brep_area, brep_volume_default},
    nurbs::b_spline_surface_n_lib::p2::EvaluateFlags,
    primitive::api_primitives::create_partial_cylinder,
    surface::{from_parameters::from_parameters, surface::{Surface, SurfaceKind}},
    topology::{
        api_files::read_brep_from_file,
        brep::{p1::{edges, faces, vertices}, p2::is_manifold_solid, p3::new_brep, p10::TopologyEnv, sheet::face_on},
        database_io::{DatabaseReader, DatabaseWriter, FileType},
        face::p3::{FaceBreps, FaceIntersectOptions, face_intersect_breps},
        geometry_write::write_surface,
        topology::NotifyRecords,
    },
};
use std::error::Error;

const VERSION: u64 = 42;
const JOIN_BODY: &[u8] = include_bytes!("../../../../.reference/solidcore-legacy/crates/solidcore/tests/data/curved_strip_join_body.smb");
const JOIN_KEPT: &[u8] = include_bytes!("../../../../.reference/solidcore-legacy/crates/solidcore/tests/data/curved_strip_join_kept.smb");

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| run().map_err(|error| error.to_string()))?
        .join().map_err(|_| "the coincident face reference panicked")??;
    Ok(())
}

fn run() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let mut body = load(&mut kernel, JOIN_BODY)?;
    let mut kept = load(&mut kernel, JOIN_KEPT)?;
    for (key, body) in [("archived-body", &body), ("archived-kept", &kept)] {
        let mut count = 0;
        for id in faces(body, None)? {
            if body.face(id)?.surface.as_ref().and_then(Surface::procedural_blend).is_some() {
                count += 1;
            }
        }
        row(key, [
            faces(body, None)?.len() as f64, edges(body, None)?.len() as f64, vertices(body, None)?.len() as f64,
            f64::from(is_manifold_solid(body)?), f64::from(count)
        ]);
    }
    let surface = faces(&kept, None)?.into_iter()
        .filter_map(|face| kept.face(face).ok()?.surface.as_ref())
        .find(|surface| matches!(surface.kind(), SurfaceKind::ProceduralBlend(_)))
        .ok_or("missing archived blend")?;
    for (key, format) in [("archived-blend-ascii", FileType::Ascii),
        ("archived-blend-little", FileType::Binary), ("archived-blend-big", FileType::ByteSwap)]
    {
        let mut writer = DatabaseWriter::open_for_write(format).with_round_trip_doubles(true);
        writer.write_type(surface.type_code(), None);
        write_surface(surface, &mut writer, VERSION)?;
        let bytes = writer.into_bytes();
        let hex = bytes.iter().map(|byte| format!("{byte:02x}")).collect::<String>();
        println!("{key}-data\t{}", serde_json::to_string(&hex)?);

        let mut reader = DatabaseReader::new();
        reader.open_for_read(bytes, format);
        reader.set_version(VERSION);
        let type_code = reader.read_type(false)?.type_code.ok_or("missing surface type")?;
        let reopened = Surface::read_from_db(&kernel, type_code, &mut reader, VERSION)?;
        let SurfaceKind::ProceduralBlend(blend) = reopened.kind() else {
            return Err("missing procedural definition".into());
        };
        let domain = blend.net().natural_uv_domain();
        let mut values = vec![reader.in_stream().ok_or("missing stream")?.position() as f64,
            domain.min().x, domain.min().y, domain.max().x, domain.max().y];
        let (offset, scale, swapped) = blend.definition_map();
        values.extend([offset[0], offset[1], scale[0], scale[1], f64::from(swapped)]);
        for (u, v) in [(0.12, 0.2), (0.47, 0.58), (0.82, 0.74)] {
            let uv = domain.evaluate(u, v);
            let jets = reopened.evaluate(&kernel, uv, 1, 1, EvaluateFlags::default())?;
            let net_point = blend.net().evaluate(uv, 0, 0, EvaluateFlags::default())?[0][0];
            values.extend([uv.x, uv.y]);
            for point in [jets[0][0], jets[1][0], jets[0][1], net_point] {
                values.extend([point.x, point.y, point.z]);
            }
        }
        row(key, values);
    }

    let first = body.face_list()[4];
    let second = kept.face_list()[0];
    capture_pair("archived-cylinder-pair", &kernel, &mut body, &mut kept, first, second)?;
    let first = body.face_list()[9];
    let second = kept.face_list()[1];
    capture_pair("archived-plate-boundary", &kernel, &mut body, &mut kept, first, second)?;

    let blend = kept.face(kept.face_list()[3])?.surface.as_ref().ok_or("missing blend face")?;
    let SurfaceKind::ProceduralBlend(definition) = blend.kind() else {
        return Err("missing archived blend parameters".into());
    };
    let mut rail = Vec::new();
    let domain = definition.net().natural_uv_domain();
    for u in [0., 0.25, 0.5, 0.75, 1.] {
        let p = blend.evaluate_point(&kernel, domain.evaluate(u, 1.))?;
        rail.extend([p.x, p.y, p.z]);
    }
    row("archived-blend-rail", rail);

    for (key, a, b) in [
        ("coincident-cylinder-partial", [[0.15, 1.8], [-1., 2.]], [[-0.2, 1.2], [0.25, 3.]]),
        ("coincident-cylinder-seam", [[0., std::f64::consts::TAU], [-1., 2.]], [[-0.35, 0.42], [0.25, 3.]]),
    ] {
        let (mut a, f) = cylinder_sheet(&mut kernel, a)?;
        let (mut b, g) = cylinder_sheet(&mut kernel, b)?;
        capture_pair(key, &kernel, &mut a, &mut b, f, g)?;
    }
    for (name, swap) in [("overlapping-cylinder-sectors", false), ("swapped-cylinder-sectors", true)] {
        let mut values = Vec::new();
        for op in [BooleanOperation::Union, BooleanOperation::Intersection, BooleanOperation::Difference] {
            let mut a = create_partial_cylinder(&mut kernel, Vec3::ZERO, 2., 2., 10., 85.)?;
            let mut b = create_partial_cylinder(&mut kernel, Vec3::new(0., 0., 1.), 2., 2., 35., 110.)?;
            if swap { std::mem::swap(&mut a, &mut b); }
            let mut result = boolean(&mut kernel, a, b, op)?.result;
            values.extend([f64::from(is_manifold_solid(&result)?),
                brep_area(&kernel, &mut result, 1e-7)?,
                brep_volume_default(&kernel, &mut result, 1e-7)?]);
        }
        row(name, values);
    }
    Ok(())
}

fn cylinder_sheet(kernel: &mut Kernel, bounds: [[f64; 2]; 2]) -> Result<(Brep, solidcore::FaceId), Box<dyn Error>> {
    let cylinder = EvalSurface::Cylinder {
        frame: Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] },
        radius: 2.,
    };
    let (support, domain) = from_parameters(kernel, &cylinder, bounds)?;
    let mut body = new_brep(kernel, USE_DEFAULT, USE_DEFAULT)?;
    let face = face_on(kernel, &mut body, support, &domain)?;
    Ok((body, face))
}

fn capture_pair(key: &str, kernel: &Kernel, a: &mut Brep, b: &mut Brep, first: solidcore::FaceId,
    second: solidcore::FaceId) -> Result<(), Box<dyn Error>>
{
    let result = face_intersect_breps(kernel, FaceBreps::Two(a, b), first, second, 5e-6, 1.,
        &FaceIntersectOptions { want_points: true, ..Default::default() })?;
    let points = result.points_3d.unwrap_or_default();
    let mut values = vec![result.curves_3d.len() as f64, points.len() as f64];
    for curve in &result.curves_3d {
        let interval = curve.natural_interval();
        for fraction in [0., 0.25, 0.5, 0.75, 1.] {
            let p = curve.evaluate_point(kernel, interval.evaluate(fraction))?;
            values.extend([p.x, p.y, p.z]);
        }
    }
    row(key, values);
    Ok(())
}

fn load(kernel: &mut Kernel, bytes: &[u8]) -> Result<Brep, Box<dyn Error>> {
    let fresh = Brep::new();
    let mut attributes = AttributeStore::new();
    let mut records = NotifyRecords::new();
    let mut env = TopologyEnv {
        all_attributes: &[], attributes: &mut attributes, records: &mut records,
        key_of: &|entity| fresh.owner_identity(entity), next_key: 1 << 50,
    };
    let mut body = read_brep_from_file(kernel, Some(bytes.to_vec()), false, false, &mut env)?;
    body.refresh_cached_topology();
    Ok(body)
}

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
