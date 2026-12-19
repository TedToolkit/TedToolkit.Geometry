// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{
    Brep, Kernel,
    geom::attribute::AttributeStore,
    kernel::UpstreamFixes,
    topology::{
        api_files::read_brep_from_file,
        brep::p10::TopologyEnv,
        face::p3::{FaceBreps, FaceIntersectOptions, face_intersect_breps},
        topology::NotifyRecords,
    },
};
use std::{collections::BTreeMap, env, error::Error, fs, path::PathBuf};

const FACE_TOLERANCE: f64 = 5e-6;
const ANGLE_TOLERANCE_DEGREES: f64 = 1.;
const LEGACY_STATIONS: [f64; 5] = [0., 0.25, 0.5, 0.75, 1.];
const DETAIL_STATIONS: [f64; 9] = [0., 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.];

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = env::args_os().skip(1);
    let data = args.next().map_or_else(
        || {
            PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../../../externals/solidcraft/solidcore/crates/solidcore-kernel/tests/data")
        },
        PathBuf::from,
    );
    if args.next().is_some() {
        return Err("usage: archived-cylinder-baseline [native fixture directory]".into());
    }
    let body = fs::read(data.join("curved_strip_join_body.smb"))?;
    let kept = fs::read(data.join("curved_strip_join_kept.smb"))?;
    let observations = std::thread::Builder::new()
        .stack_size(32 * 1024 * 1024)
        .spawn(move || capture(&body, &kept).map_err(|error| error.to_string()))?
        .join()
        .map_err(|_| "archived cylinder pair capture panicked")??;
    println!(
        "{}",
        serde_json::to_string_pretty(&serde_json::json!({ "observations": observations }))?
    );
    Ok(())
}

fn capture(body: &[u8], kept: &[u8]) -> Result<BTreeMap<String, Vec<f64>>, Box<dyn Error>> {
    let mut observations = BTreeMap::new();
    for (key, reverse, with_uv) in [
        ("archived-cylinder-pair", false, false),
        ("archived-cylinder-pair-reversed", true, false),
        ("archived-cylinder-pair-uv", false, true),
        ("archived-cylinder-pair-reversed-uv", true, true),
    ] {
        let mut kernel = Kernel {
            fixes: UpstreamFixes::all(),
            ..Kernel::default()
        };
        // The face query updates trimmed surface caches and face classifications.
        // Reopen both archived bodies before swapping the operands.
        let mut body = load(&mut kernel, body)?;
        let mut kept = load(&mut kernel, kept)?;
        let body_face = *body.face_list().get(4).ok_or("missing archived body face F4")?;
        let kept_face = *kept.face_list().first().ok_or("missing archived kept face F0")?;
        let (breps, first, other) = if reverse {
            (FaceBreps::Two(&mut kept, &mut body), kept_face, body_face)
        } else {
            (FaceBreps::Two(&mut body, &mut kept), body_face, kept_face)
        };
        let result = face_intersect_breps(
            &kernel,
            breps,
            first,
            other,
            FACE_TOLERANCE,
            ANGLE_TOLERANCE_DEGREES,
            &FaceIntersectOptions {
                want_points: true,
                want_this_uv_curves: with_uv,
                want_other_uv_curves: with_uv,
                ..FaceIntersectOptions::default()
            },
        )?;
        let points = result.points_3d.ok_or("point output was requested")?;
        let this_uv = result.this_uv_curves;
        let other_uv = result.other_uv_curves;
        let (body_uv, kept_uv) = if reverse {
            (other_uv, this_uv)
        } else {
            (this_uv, other_uv)
        };
        let mut summary = vec![result.curves_3d.len() as f64, points.len() as f64];
        for (index, curve) in result.curves_3d.iter().enumerate() {
            let interval = curve.natural_interval();
            if !interval.is_bounded() || interval.min() > interval.max() {
                return Err(format!("{key}: returned an invalid interval for curve {index}").into());
            }
            for station in LEGACY_STATIONS {
                let point = curve.evaluate_point(&kernel, interval.evaluate(station))?;
                summary.extend([point.x, point.y, point.z]);
            }
            let mut spatial = vec![interval.min(), interval.max()];
            for station in DETAIL_STATIONS {
                let point = curve.evaluate_point(&kernel, interval.evaluate(station))?;
                spatial.extend([point.x, point.y, point.z]);
            }
            observations.insert(format!("{key}-curve-{index:02}-xyz"), spatial);
        }
        // Keep each reported array in its own order and preserve empty slots.
        for (label, curves) in [("body", body_uv), ("kept", kept_uv)] {
            let Some(curves) = curves else { continue };
            observations.insert(format!("{key}-{label}-uv-count"), vec![curves.len() as f64]);
            for (index, curve) in curves.iter().enumerate() {
                let mut samples = Vec::new();
                if let Some(curve) = curve {
                    let interval = curve.natural_interval();
                    samples.extend([interval.min(), interval.max()]);
                    for station in DETAIL_STATIONS {
                        let point = curve.evaluate_point(&kernel, interval.evaluate(station))?;
                        samples.extend([point.x, point.y]);
                    }
                }
                observations.insert(format!("{key}-{label}-uv-{index:02}"), samples);
            }
        }
        observations.insert(
            format!("{key}-points-xyz"),
            points.iter().flat_map(|point| [point.x, point.y, point.z]).collect(),
        );
        observations.insert(key.to_owned(), summary);
    }
    if observations.values().flatten().any(|value| !value.is_finite()) {
        return Err("the archived cylinder query produced a nonfinite observation".into());
    }
    Ok(observations)
}

fn load(kernel: &mut Kernel, bytes: &[u8]) -> Result<Brep, Box<dyn Error>> {
    let seed = Brep::new();
    let mut attributes = AttributeStore::new();
    let mut records = NotifyRecords::new();
    let mut environment = TopologyEnv {
        all_attributes: &[],
        attributes: &mut attributes,
        records: &mut records,
        key_of: &|entity| seed.owner_identity(entity),
        next_key: 1 << 50,
    };
    let mut loaded = read_brep_from_file(kernel, Some(bytes.to_vec()), false, false, &mut environment)?;
    loaded.refresh_cached_topology();
    Ok(loaded)
}
