// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes the pinned exact shell and cavity helpers.

use serde_json::{Value, json};
use solidcore::faceted_exchange::mend::{cavity_owners, islands, outward, shown_closed};
use solidcore::faceted_exchange::mesh::Mesh;

fn number(x: f64) -> Value {
    if x.is_nan() { json!("NaN") } else { json!(x) }
}

fn mesh(value: &Mesh) -> Value {
    let points = value.positions().iter().map(|p| p.map(number)).collect::<Vec<_>>();
    json!({"points": points, "triangles": value.triangles()})
}

fn closed(key: &str, input: &Mesh) {
    let observation = json!({"input": mesh(input), "shown": shown_closed(input), "quantized": input.is_closed(),
        "islands": islands(input).iter().map(mesh).collect::<Vec<_>>()});
    println!("record\t{key}\t{observation}");
}

fn owners(key: &str, input: &[Mesh]) {
    let assigned = cavity_owners(input).ok();
    println!("record\t{key}\t{}", json!({"shells": input.iter().map(mesh).collect::<Vec<_>>(), "owners": assigned}));
}

fn orient(key: &str, input: &Mesh) {
    let result = outward(input).ok();
    let observation = json!({"input": mesh(input), "output": result.as_ref().map(mesh), "volume": result.as_ref().map(Mesh::volume_mm3)});
    println!("record\t{key}\t{observation}");
}

fn cube(from: f64, to: f64) -> Mesh {
    let (l, h) = (from, to);
    let points = vec![[l,l,l],[h,l,l],[h,h,l],[l,h,l],[l,l,h],[h,l,h],[h,h,h],[l,h,h]];
    let faces = vec![[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
    Mesh::new(points, faces)
}

fn reverse(mut mesh: Mesh) -> Mesh {
    mesh.turn_inside_out();
    mesh
}

fn main() {
    let large = cube(0., 10.);
    let inside = reverse(cube(2., 3.));
    let far = reverse(cube(20., 21.));
    let beginning = cube(0., 1.);
    let touching = cube(1., 2.);
    closed("empty-shell", &Mesh::default());
    let mut interleaved = beginning.clone();
    interleaved.append(&cube(3., 4.));
    closed("separate-closed-islands", &interleaved);
    let mut vertex = beginning.clone();
    vertex.append(&touching);
    closed("vertex-contact-island", &vertex);
    let mut exploded = Mesh::default();
    for t in beginning.triangles() {
        let p = t.map(|i| beginning.positions()[i as usize]);
        exploded.push_face(&p, &[[0,1,2]]);
    }
    closed("exact-exploded-corners", &exploded);
    let mut points = exploded.positions().to_vec();
    points[0][0] = 0.0002;
    closed("quantized-but-not-exact", &Mesh::new(points, exploded.triangles().to_vec()));
    let mut duplicate = beginning.clone();
    duplicate.append(&beginning);
    closed("duplicate-balanced-shell", &duplicate);
    let open = Mesh::new(beginning.positions().to_vec(), beginning.triangles()[1..].to_vec());
    closed("open-shell-retained", &open);
    let malformed = Mesh::new(beginning.positions().to_vec(), vec![[0,1,180]]);
    closed("bad-shell-index", &malformed);
    owners("smallest-enclosing-shell", &[large.clone(), inside.clone(), cube(1., 4.), far.clone()]);
    owners("inward-outside-is-unowned", &[large.clone(), far.clone()]);
    owners("same-size-is-unowned", &[large.clone(), reverse(large.clone())]);
    owners("only-outward-shells", &[large.clone(), beginning.clone()]);
    let mut bad_faces = large.triangles().to_vec();
    bad_faces.push([0,1,180]);
    owners("invalid-owner-triangle", &[Mesh::new(large.positions().to_vec(), bad_faces), inside.clone()]);
    let mut material = large;
    material.append(&inside);
    material.append(&far);
    orient("orient-keep-cavity", &material);
    orient("orient-flip-detached-inward", &far);
    orient("orient-open-sheet", &open);
    orient("orient-bad-index", &malformed);
    orient("orient-nonfinite", &Mesh::new(vec![[0.,0.,f64::NAN]], vec![]));
}
