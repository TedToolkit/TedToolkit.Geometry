// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes sampled capped and hollow tubes along straight and mitred paths.

use serde_json::json;
use solidcore::faceted_exchange::mesh::Mesh;

fn capture(key: &str, path: &[[f64; 3]], radius: f64, bore: Option<f64>, sides: u32) {
    let value = match bore {
        Some(inner) => Mesh::hollow_tube(path, radius, inner, sides),
        None => {
            let mesh = Mesh::tube(path, radius, sides);
            (!mesh.is_empty()).then_some(mesh)
        }
    }.map(|mesh| json!({"points": mesh.positions(), "triangles": mesh.triangles(),
        "volume": mesh.volume_mm3(), "bounds": mesh.bounds(), "closed": mesh.is_closed()}));
    let observation = json!({"path": path, "radius": radius, "bore": bore, "sides": sides, "mesh": value});
    println!("record\t{key}\t{observation}");
}

fn main() {
    let origin = [0.; 3];
    let vertical = [origin, [0., 0., 1000.]];
    capture("vertical", &vertical, 4., None, 8);
    capture("horizontal", &[origin, [1000., 0., 0.]], 4., None, 8);
    capture("oblique", &[origin, [300., -400., 1200.]], 4., None, 8);
    capture("negative-axis", &[origin, [0., -30., 0.]], 2., None, 5);
    let bent = [origin, [0., 0., 500.], [300., 0., 500.]];
    capture("right-angle", &bent, 4., None, 8);
    capture("hollow", &vertical, 4., Some(3.), 8);
    capture("hollow-mitres", &[origin, [0., 0., 70.], [40., 0., 70.], [40., -45., 70.]], 4., Some(3.), 9);
    capture("near-hairpin", &[origin, [40., 0., 0.], [5., 1., 0.]], 4., None, 7);
    capture("repeated-path-points", &[origin, [0., 0., 1e-10], [0., 0., 40.], [0., 0., 40.], [0., 120., 40.]], 5., Some(0.5), 7);
    capture("minimum-section", &vertical, 4., None, 3);
    capture("collapsed-path", &[origin, [0., 0., 1e-10]], 4., None, 8);
    capture("empty-path", &[], 4., Some(3.), 8);
    capture("too-few-sides", &vertical, 4., None, 2);
    capture("nonpositive-radius", &vertical, 0., None, 8);
    capture("zero-bore", &vertical, 4., Some(0.), 8);
    capture("bore-equals-radius", &vertical, 4., Some(4.), 8);
}
