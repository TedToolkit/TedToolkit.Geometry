//! Observes exact face and edge lineage from the pinned Record implementation.

use solidcore_record::brep::history::{mark_shared_split, Change, EdgeOrigin as E, EdgeProv, FaceOrigin as F, FaceProv, History, Side};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let (outer, inner) = composition();
    let composed = outer.clone().substituted(1, &inner)?;
    composed.check_counts((6, 3), &[(3, 1), (4, 4), (5, 8), (6, 1)])?;
    emit("substitute", &composed);

    let merged = merging();
    emit("renumber", &merged.clone().renumbered(&[Some(0), Some(0)], 1)?);
    let old = History { operands: 1, faces: vec![face(Change::Kept, vec![f(0, 1)]), face(Change::Kept, vec![f(0, 1)])],
        edges: vec![edge(vec![0], vec![e(0, 2)])] };
    emit("compose", &merged.over(&[&old, &old])?);

    let sketch = History { operands: 0, faces: vec![face(Change::Generated, vec![F::Profile { segment: 8 }])], edges: vec![] };
    let later = History { operands: 3, faces: vec![face(Change::Kept, vec![f(1, 0)]), face(Change::Modified, vec![f(2, 2)])],
        edges: vec![edge(vec![0, 1], vec![e(2, 3)])] };
    emit("profile", &later.substituted(1, &sketch)?.renumbered(&[None, Some(0)], 1)?);

    let mut shared = History { operands: 1, faces: vec![face(Change::Kept, vec![f(0, 1)]), face(Change::Modified, vec![f(0, 1)]),
        face(Change::Generated, vec![f(0, 1)]), face(Change::Kept, vec![f(0, 2)])], edges: vec![] };
    mark_shared_split(&mut shared.faces);
    emit("shared", &shared);

    let empty = History { operands: 0, faces: vec![face(Change::Generated, vec![])], edges: vec![edge(vec![], vec![])] };
    let offset = History { operands: 1, faces: vec![face(Change::Generated, vec![F::Offset { operand: 0, face: 0 }])], edges: vec![] };
    let blend = History { operands: 1, faces: vec![face(Change::Generated, vec![F::Edge { operand: 0, edge: 0 }])], edges: vec![] };
    let meeting = History { operands: 1, faces: vec![], edges: vec![edge(vec![], vec![E::meet(f(0, 0), F::Cap { end: true })])] };
    let invalid_face = History { operands: 1, faces: vec![face(Change::Kept, vec![f(0, 8)])], edges: vec![] };
    let mut work = offset.clone();
    let failures = [outer.substituted(3, &inner).is_err(), work.substitute(0, &empty).is_err(), work == offset,
        blend.substituted(0, &empty).is_err(), meeting.substituted(0, &empty).is_err(),
        invalid_face.clone().substituted(0, &empty).is_err(), invalid_face.check_counts((1, 0), &[(2, 0)]).is_err(),
        invalid_face.renumbered(&[None], 0).is_err(), shared.renumbered(&[Some(1)], 1).is_err()];
    print!("exact-history-refusals");
    for result in failures { print!("\t{}", u8::from(result)); }
    println!();
    Ok(())
}

fn composition() -> (History, History) {
    let inner = History { operands: 2, faces: vec![face(Change::Kept, vec![f(0, 3)]), face(Change::Merged, vec![f(0, 1), f(1, 4)])],
        edges: vec![edge(vec![0], vec![e(1, 7)]), edge(vec![0, 1], vec![e(1, 7), E::meet(f(1, 4), f(0, 1))])] };
    let outer = History { operands: 3, faces: vec![face(Change::Kept, vec![f(1, 0)]), face(Change::Modified, vec![f(1, 0)]),
        face(Change::Kept, vec![f(1, 1)]), face(Change::Generated, vec![F::Offset { operand: 1, face: 0 }, F::Edge { operand: 1, edge: 0 }]),
        face(Change::Kept, vec![f(2, 5)]), face(Change::Generated, vec![F::Cap { end: true }, F::Profile { segment: 1 }])],
        edges: vec![edge(vec![0, 2], vec![e(1, 1), e(0, 0)]),
            edge(vec![2, 4], vec![E::meet(f(1, 1), f(0, 2)), E::meet(f(0, 2), f(1, 1))]), edge(vec![5], vec![])] };
    (outer, inner)
}

fn merging() -> History {
    let a = f(0, 1);
    let b = f(1, 1);
    History { operands: 2, faces: vec![face(Change::Merged, vec![b, a])],
        edges: vec![edge(vec![0], vec![E::meet(Side::new([b, a, b]).unwrap(), Side::from(b)), e(1, 0), e(0, 0)])] }
}

fn f(operand: usize, face: usize) -> F { F::Face { operand, face } }
fn e(operand: usize, edge: usize) -> E { E::Edge { operand, edge } }
fn face(change: Change, origins: Vec<F>) -> FaceProv { FaceProv { change, origins } }
fn edge(faces: Vec<usize>, origins: Vec<E>) -> EdgeProv { EdgeProv { faces, origins } }

fn emit(key: &str, history: &History) {
    let mut row = vec![history.operands as i64, history.faces.len() as i64, history.edges.len() as i64];
    for face in &history.faces {
        row.push(face.change as i64);
        encode_face_origins(&mut row, &face.origins);
    }
    for edge in &history.edges {
        row.push(edge.faces.len() as i64);
        row.extend(edge.faces.iter().map(|&face| face as i64));
        row.push(edge.origins.len() as i64);
        for origin in &edge.origins {
            match origin {
                E::Edge { operand, edge } => row.extend([0, *operand as i64, *edge as i64]),
                E::Meet { a, b } => {
                    row.push(1);
                    encode_face_origins(&mut row, a.origins());
                    encode_face_origins(&mut row, b.origins());
                }
            }
        }
    }
    print!("exact-history-{key}");
    for value in row { print!("\t{value}"); }
    println!();
}

fn encode_face_origins(row: &mut Vec<i64>, origins: &[F]) {
    row.push(origins.len() as i64);
    for origin in origins {
        row.extend(match *origin {
            F::Face { operand, face } => [0, operand as i64, face as i64],
            F::Profile { segment } => [1, -1, segment as i64],
            F::Cap { end } => [2, -1, i64::from(end)],
            F::Edge { operand, edge } => [3, operand as i64, edge as i64],
            F::Offset { operand, face } => [4, operand as i64, face as i64],
        });
    }
}
