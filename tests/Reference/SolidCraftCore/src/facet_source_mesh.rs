// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes source facet welding, measures, and the geometry-preserving mesh operations.

use serde_json::{Value, json};
use solidcore::faceted_exchange::mesh::{Mesh, weld};

fn number(value: f64) -> Value {
    if value.is_nan() { json!("NaN") } else { json!(value) }
}

fn mesh(points: &[[f64; 3]], triangles: &[[u32; 3]]) -> Value {
    let points = points.iter().map(|point| point.map(number)).collect::<Vec<_>>();
    json!({"points": points, "triangles": triangles})
}

fn measured(key: &str, points: &[[f64; 3]], triangles: &[[u32; 3]]) {
    let source = Mesh::new(points.to_vec(), triangles.to_vec());
    let outward = source.clone().outwards();
    let result = json!({"input": mesh(points, triangles), "volume": source.volume_mm3(), "area": source.area_mm2(),
        "center": source.middle(), "bounds": source.bounds(), "closed": source.is_closed(), "outward": outward.triangles()});
    println!("record\t{key}\t{result}");
}

fn welded(key: &str, points: &[[f64; 3]], triangles: &[[u32; 3]], tolerance: f64) {
    let result = weld(points, triangles, tolerance).ok().map(|(p, t)| mesh(&p, &t));
    let observation = json!({"input": mesh(points, triangles), "tolerance": number(tolerance), "welded": result});
    println!("record\t{key}\t{observation}");
}

fn main() {
    let p = [[0., 0., 0.], [0.8, 0., 0.], [1.6, 0., 0.], [0., 3., 0.]];
    welded("nontransitive", &p, &[[1, 2, 3], [0, 1, 3]], 1.);
    welded("bad-index", &p, &[[0, 1, 4]], 1.);
    welded("zero-tolerance", &p, &[], 0.);
    welded("nan-tolerance", &p, &[], f64::NAN);
    welded("overflowed-cell-width", &p, &[], f64::MAX);
    welded("nonfinite-point", &[[0., f64::NAN, 0.]], &[], 1.);
    welded("empty-weld", &[], &[], 1.);
    welded("cell-search-order", &[[-0.7, 0., 0.], [0.7, 0., 0.], [0., 0., 0.], [0., 2., 0.]], &[[0, 2, 3]], 1.);
    welded("saturated-cells", &[[-1e20, 0., 0.], [1e20, 0., 0.], [1e20, 0.25, 0.], [-1e20, 0., 1.]], &[], 0.5);

    let p = [[0., 0., 0.], [2., 0., 0.], [0., 3., 0.], [0., 0., 4.]];
    let tetra = [[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]];
    measured("tetrahedron", &p, &tetra);
    measured("reversed", &p, &tetra.map(|[a, b, c]| [a, c, b]));
    let shifted = p.map(|[x, y, z]| [x + 1e9, y - 1e9, z + 1e9]);
    measured("translated", &shifted, &tetra);
    let mut unused = p.to_vec();
    unused.push([f64::NAN, 3., 2.]);
    measured("unreferenced-nonfinite-corner", &unused, &tetra);
    measured("balanced-duplicate-faces", &p, &[tetra, tetra].concat());
    measured("missing-index", &p, &[[0, 1, 2], [0, 1, 9]]);
    measured("open-volume", &p, &[[1, 2, 3]]);
    measured("empty-mesh", &[], &[]);
    measured("point-mean", &p, &[]);

    let mut points = Vec::new();
    let mut faces = Vec::new();
    for (i, triangle) in tetra.iter().enumerate() {
        let first = points.len() as u32;
        points.extend(triangle.map(|id| {
            let [x, y, z] = p[id as usize];
            [x + i as f64 * 0.0001, y, z]
        }));
        faces.push([first, first + 1, first + 2]);
    }
    measured("quantized-closure", &points, &faces);
    points[11][0] += 0.0005;
    measured("quantized-open", &points, &faces);

    let mut appended = Mesh::new(p.to_vec(), vec![tetra[0]]);
    let other = Mesh::new(shifted.to_vec(), vec![tetra[1]]);
    appended.append(&other);
    appended.map_positions(|[x,y,z]| [x + 7., y - 11., z * 2.]);
    appended.turn_inside_out();
    let result = json!({"first": mesh(&p, &[tetra[0]]), "second": mesh(&shifted, &[tetra[1]]),
        "combined": mesh(appended.positions(), appended.triangles())});
    println!("record\tappend-map-reverse\t{result}");
}
