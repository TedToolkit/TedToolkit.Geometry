// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes signed faceted volume and its eligibility checks in pinned SolidCore Ops.

use serde_json::json;
use solidcore_ops::{boolean::{BooleanOp, boolean, union_all}, faceted_volume, make_box};
use solidcore_record::brep::{Brep, Curve, Shell};

fn emit(key: &str, record: &Brep, include_geometry: bool) {
    let (volume, error) = match faceted_volume(record) {
        Ok(value) => (value, None),
        Err(error) => (None, Some(error.to_string())),
    };
    println!("record\t{key}\t{}", json!({"geometry": include_geometry.then_some(record), "volume": volume, "error": error}));
}

fn main() {
    let b = make_box([1.0, -2.0, 3.0], [2.0, 3.0, 4.0]).unwrap().to_record().unwrap().0;
    emit("box", &b, true);
    let far = make_box([100_000.0, -70_000.0, 40_000.0], [2.0, 3.0, 4.0]).unwrap().to_record().unwrap().0;
    emit("translated", &far, true);
    let cavity = boolean(make_box([0.0; 3], [10.0; 3]).unwrap(), make_box([2.0; 3], [2.0, 3.0, 4.0]).unwrap(), BooleanOp::Subtract)
        .unwrap().unwrap().to_record().unwrap().0;
    emit("cavity", &cavity, true);
    let concave = union_all(vec![make_box([0.0; 3], [4.0, 1.5, 2.0]).unwrap(), make_box([0.0, 1.0, 0.0], [1.5, 3.0, 2.0]).unwrap()])
        .unwrap().to_record().unwrap().0;
    emit("concave", &concave, true);

    let mut reversed = b.clone();
    for shell in &mut reversed.shells {
        if let Shell::Faces { faces, .. } = shell {
            for face in faces { face.forward = !face.forward; }
        }
    }
    emit("reversed", &reversed, false);
    let mut wrong = b.clone();
    if let Shell::Faces { faces, .. } = &mut wrong.shells[0] { faces[0].forward = !faces[0].forward; }
    emit("inconsistent", &wrong, false);
    let mut open = b.clone();
    if let Shell::Faces { faces, .. } = &mut open.shells[0] { faces.pop(); }
    emit("open", &open, false);
    let mut duplicate = b.clone();
    if let Shell::Faces { faces, .. } = &mut duplicate.shells[0] { faces.push(faces[0]); }
    emit("duplicated-face", &duplicate, false);
    let mut unpaired = b.clone();
    unpaired.edges[0].uses.pop();
    emit("unpaired-edge", &unpaired, false);
    let mut curved = b.clone();
    curved.edges[0].curve = Curve::Polyline { points: vec![[0.0; 3], [1.0, 0.0, 0.0]] };
    emit("curved-edge", &curved, false);
    let mut wire = b;
    wire.shells.push(Shell::Wire { edges: vec![0] });
    emit("wire-shell", &wire, false);
}
