// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes bounded boolean difference over the pinned source facets.

use serde_json::{Value, json};
use solidcore::faceted_exchange::difference::{Difference, subtract};
use solidcore::faceted_exchange::mesh::Mesh;

type P = [f64; 3];
type T = [u32; 3];

fn number(x: f64) -> Value {
    if x.is_nan() { json!("NaN") } else { json!(x) }
}

fn mesh(p: &[P], t: &[T]) -> Value {
    let points = p.iter().map(|p| p.map(number)).collect::<Vec<_>>();
    json!({"points": points, "triangles": t})
}

fn compare(key: &str, a: (&[P], &[T]), b: (&[P], &[T]), tolerance: f64, budget: usize) {
    let (kind, result, volume) = match subtract(a, b, tolerance, budget) {
        Ok(Difference::Unchanged) => ("Unchanged".to_string(), None, None),
        Ok(Difference::Facets { positions, triangles }) => {
            let result = Mesh::new(positions, triangles);
            ("Facets".to_string(), Some(mesh(result.positions(), result.triangles())), Some(result.volume_mm3()))
        }
        Err(refusal) => (format!("{refusal:?}"), None, None),
    };
    let observation = json!({"left": mesh(a.0,a.1), "right": mesh(b.0,b.1), "tolerance": number(tolerance),
        "budget": budget, "kind": kind, "result": result, "volume": volume});
    println!("record\t{key}\t{observation}");
}

fn cuboid(lo: P, hi: P) -> [P; 8] {
    let [x0, y0, z0] = lo;
    let [x1, y1, z1] = hi;
    [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
        [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]]
}

fn main() {
    let faces = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],
        [1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
    let left = cuboid([0., 0., 0.], [4., 4., 4.]);
    let overlap = cuboid([1., 1., 1.], [5., 5., 5.]);
    let touch = cuboid([4., 0., 0.], [6., 4., 4.]);
    let thin = cuboid([4. - 0.00001, 0., 0.], [6., 4., 4.]);
    let inside = cuboid([1., 1., 1.], [2., 2., 2.]);
    let enclosing = cuboid([-1., -1., -1.], [7., 7., 7.]);
    let original = (&left[..], &faces[..]);
    let max = 100_000;
    let tol = 1e-4;
    compare("corner-cut", original, (&overlap, &faces), tol, max);
    compare("internal-cavity", original, (&inside, &faces), tol, max);
    compare("enclosing-tool", original, (&enclosing, &faces), tol, max);
    compare("identical-boundaries", original, original, tol, max);
    compare("contact-only", original, (&touch, &faces), tol, 0);
    compare("overlap-below-tolerance", original, (&thin, &faces), tol, 0);
    compare("empty-tool", original, (&[], &[]), tol, 0);
    compare("work-limit", original, (&overlap, &faces), tol, 3);
    compare("fragment-budget-limit", original, (&overlap, &faces), tol, 100);
    compare("invalid-tolerance", original, (&overlap, &faces), 0., max);
    let mut malformed = faces;
    malformed[3][2] = 100;
    compare("invalid-overlapping-facet", original, (&overlap, &malformed), tol, max);
    compare("irrelevant-invalid-index", original, (&touch, &malformed), tol, 0);
    let mut nonfinite = overlap;
    nonfinite[7][0] = f64::NAN;
    compare("invalid-point", original, (&nonfinite, &faces), tol, max);
    let shift = |[x,y,z]: P| [x + 1e9, y - 1e9, z + 5e9];
    let (l, r) = (left.map(shift), overlap.map(shift));
    compare("translated-cut", (&l, &faces), (&r, &faces), tol, max);
    let tetra = [[0.,0.,0.],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]];
    let t = [[0,2,1],[0,1,3],[1,2,3],[2,0,3]];
    let shifted = tetra.map(|[x,y,z]| [x + 0.2, y + 0.2, z + 0.2]);
    compare("skew-tetrahedron-cut", (&tetra, &t), (&shifted, &t), tol, max);
}
