// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the original #2368 SMB through public Ops rather than only the FilletSession.

use serde_json::{Value, json};
use solidcore::{
    Brep, Kernel,
    geom::attribute::AttributeStore,
    kernel::UpstreamFixes,
    math::Point3,
    query::api_queries::edge_closest_point,
    topology::{
        EdgeId, api_files::read_brep_from_file, brep::p10::TopologyEnv, loopuse,
        topology::NotifyRecords,
    },
};
use solidcore_convert::brep::to_kernel;
use solidcore_ops::{
    Body, CheckLevel,
    blend::{Blend, BlendOptions, Blended, Corners, blend, blend_ordered},
    session,
};
use solidcore_record::brep::Brep as Record;
use std::{env, fs, path::PathBuf};

const RADIUS: f64 = 2.0;
const PICK_POINTS: [[f64; 3]; 2] = [[20.0, 0.87489, 10.0], [32.87489, 8.0, 10.0]];
const ACCURACY: f64 = 1e-10;
type ProbeResult<T> = Result<T, String>;

fn main() -> ProbeResult<()> {
    let mut args = env::args_os().skip(1);
    let smb = args.next().map_or_else(
        || PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(
            "../../../externals/solidcraft/solidcore/crates/solidcore/tests/data/issue_2368_solidcraft_together_r2.smb"),
        PathBuf::from,
    );
    if args.next().is_some() {
        return Err("usage: mixed-round-rollover [SMB]".to_owned());
    }
    let outcomes = std::thread::Builder::new()
        .stack_size(32 * 1024 * 1024)
        .spawn(move || capture(smb))
        .map_err(|error| format!("{error:#?}"))?
        .join()
        .map_err(|_| "native probe thread panicked".to_owned())??;
    println!("{}", serde_json::to_string_pretty(&outcomes).map_err(|error| error.to_string())?);
    Ok(())
}

fn capture(smb: PathBuf) -> ProbeResult<Value> {
    let bytes = fs::read(&smb).map_err(|error| error.to_string())?;
    let fixes = UpstreamFixes::all();
    session::set_fixes(fixes.flags().filter_map(|(name, on)| on.then_some(name)))
        .map_err(|error| format!("{error:#?}"))?;

    let mut kernel = Kernel { fixes, ..Kernel::default() };
    let source = load_smb(&mut kernel, &bytes)?;
    let picks = pick_pair(&kernel, &source, PICK_POINTS)?;
    let native_indices = picks.each_ref().map(|pick| pick.list_index);
    let measurement_body = Body::from_smb(bytes.clone(), false).map_err(|error| format!("{error:#?}"))?;
    let before = measure(&measurement_body);
    let archive_record = measurement_body.to_record().map_err(|error| format!("{error:#?}"))?.0;
    let mut cases = Vec::new();
    for reversed in [false, true] {
        let body = Body::from_smb(bytes.clone(), false).map_err(|error| format!("{error:#?}"))?;
        let indices = ordered(native_indices, reversed);
        let outcome = blend(&body, Blend::Round, &indices, &[RADIUS], &[], Corners::Filled);
        cases.push(json!({
            "entry": "blend from SMB",
            "reversed": reversed,
            "native_edge_indices": indices,
            "before": before,
            "outcome": describe(outcome),
            "after": measure(&body),
        }));
    }

    cases.extend(probe_record("blend_ordered from SMB's portable record", &archive_record, PICK_POINTS)?);
    Ok(json!({
        "observations": {
            "measurement-settings": [RADIUS, ACCURACY],
        },
        "records": {
            "input": {
                "file": "issue_2368_solidcraft_together_r2.smb",
                "fixes_all": true,
                "picks": picks.each_ref().map(|pick| &pick.witness),
            },
            "public-rollover": cases,
        },
    }))
}

fn probe_record(label: &str, record: &Record, points: [[f64; 3]; 2]) -> ProbeResult<Vec<Value>> {
    let mut kernel = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let (source, source_order) = to_kernel(&mut kernel, record, true).map_err(|error| format!("{error:#?}"))?;
    let picks = pick_pair(&kernel, &source, points)?;
    let record_index = |pick: &Pick| -> ProbeResult<usize> {
        let mut indices = source_order.edges.iter().enumerate().filter_map(|(index, edge)| (*edge == pick.edge).then_some(index));
        let index = indices.next().ok_or("closest kernel edge is missing from record order")?;
        if indices.next().is_some() {
            return Err("closest kernel edge has more than one record index".to_owned());
        }
        Ok(index)
    };
    let indices = [record_index(&picks[0])?, record_index(&picks[1])?];
    let (measurement_body, _) = Body::from_record(record, true).map_err(|error| format!("{error:#?}"))?;
    let before = measure(&measurement_body);
    let mut cases = Vec::new();
    for reversed in [false, true] {
        let (body, order) = Body::from_record(record, true).map_err(|error| format!("{error:#?}"))?;
        let selected = ordered(indices, reversed);
        let outcome = blend_ordered(&body, &order, Blend::Round, &selected, &[RADIUS], &[], Corners::Filled, BlendOptions::default());
        cases.push(json!({
            "entry": label,
            "reversed": reversed,
            "record_edge_indices": selected,
            "picks": picks.each_ref().map(|pick| &pick.witness),
            "before": before,
            "outcome": describe(outcome),
            "after": measure(&body),
        }));
    }
    Ok(cases)
}

fn ordered(mut indices: [usize; 2], reversed: bool) -> [usize; 2] {
    if reversed { indices.reverse(); }
    indices
}

fn describe(outcome: solidcore_ops::Result<Blended>) -> Value {
    match outcome {
        Ok(result) => json!({ "success": true, "made": result.made, "dropped": result.dropped, "hole_count": result.holes.len() }),
        Err(error) => json!({ "success": false, "error_debug": format!("{error:#?}"), "error_display": error.to_string() }),
    }
}

fn measure(body: &Body) -> Value {
    let volume = match body.volume(ACCURACY) {
        Ok(volume) => json!({ "value": volume }),
        Err(error) => json!({ "error": format!("{error:#?}") }),
    };
    let validity = match body.check(CheckLevel::All) {
        Ok(report) => json!({ "valid": report.is_valid() }),
        Err(error) => json!({ "error": format!("{error:#?}") }),
    };
    let topology = match body.to_record() {
        Ok((record, _)) => json!({
            "faces": record.faces.len(), "edges": record.edges.len(), "vertices": record.vertices.len(),
            "loops": record.faces.iter().map(|face| face.loops.len()).sum::<usize>(),
            "shells": record.shells.len(), "regions": record.regions.len(),
        }),
        Err(error) => json!({ "error": format!("{error:#?}") }),
    };
    json!({ "volume": volume, "validity": validity, "topology": topology })
}

struct Pick {
    edge: EdgeId,
    list_index: usize,
    witness: Value,
}

fn pick_pair(kernel: &Kernel, body: &Brep, points: [[f64; 3]; 2]) -> ProbeResult<[Pick; 2]> {
    let [first, second] = points;
    let first = nearest(kernel, body, first)?;
    let second = nearest(kernel, body, second)?;
    if first.edge == second.edge {
        return Err("both witnesses selected the same edge".to_owned());
    }
    Ok([first, second])
}

fn nearest(kernel: &Kernel, body: &Brep, query: [f64; 3]) -> ProbeResult<Pick> {
    let [x, y, z] = query;
    let point = Point3::new(x, y, z);
    let (list_index, edge, hit) = body.edge_list().iter().copied().enumerate()
        .filter_map(|(index, edge)| edge_closest_point(kernel, body, edge, point).ok().map(|hit| (index, edge, hit)))
        .filter(|(_, _, hit)| hit.closest.distance.is_finite())
        .min_by(|(_, _, a), (_, _, b)| a.closest.distance.total_cmp(&b.closest.distance))
        .ok_or("no closest edge witness")?;
    let closest = hit.closest.point;
    if hit.closest.distance > 5e-6 {
        return Err(format!("nearest edge is {} from {query:?}", hit.closest.distance));
    }
    Ok(Pick { edge, list_index, witness: json!({
        "query": query, "body_edge_index": list_index, "closest": [closest.x, closest.y, closest.z],
        "distance": hit.closest.distance, "edge_parameter": hit.parameter,
    }) })
}

fn load_smb(kernel: &mut Kernel, bytes: &[u8]) -> ProbeResult<Brep> {
    let mut attributes = AttributeStore::default();
    let mut records = NotifyRecords::new();
    let mut env = TopologyEnv {
        all_attributes: &[],
        attributes: &mut attributes,
        records: &mut records,
        key_of: &loopuse::notify_ref,
        next_key: 1 << 50,
    };
    let mut body = read_brep_from_file(kernel, Some(bytes.to_vec()), false, false, &mut env)
        .map_err(|error| format!("{error:#?}"))?;
    body.refresh_cached_topology();
    Ok(body)
}
