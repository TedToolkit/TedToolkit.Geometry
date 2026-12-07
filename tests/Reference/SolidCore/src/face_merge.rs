use solidcore_ops::{
    Body, Error, boolean::{boolean, imprint, BooleanOp}, make_box, make_cylinder,
    session, stitch::{gather, merge_faces},
};
use std::error::Error as StdError;

pub fn run() -> Result<(), Box<dyn StdError>> {
    session::set_thread_fixes(solidcore::kernel::UpstreamFixes::NAMES.iter().copied())?;
    let cut = || -> Result<Body, Error> {
        Ok(imprint(make_box([0.; 3], [2.; 3])?, make_box([1., -1., -1.], [4.; 3])?)?.0)
    };
    let plain = make_box([0.; 3], [2.; 3])?;
    let (_, order) = plain.to_record()?;
    summarize("plain", &merge_faces(plain, &order, &[])?)?;

    let first = cut()?;
    summarize("imprinted", &first)?;
    let (_, order) = first.to_record()?;
    summarize("removed", &merge_faces(first, &order, &[])?)?;
    for (key, count) in [("kept", 4), ("single-kept", 1)] {
        let body = cut()?;
        let (record, order) = body.to_record()?;
        let across: Vec<_> = record.edges.iter().enumerate().filter(|(_, e)| e.vertices.iter()
            .all(|&v| (record.vertices[v as usize].point[0] - 1.).abs() < 1e-12))
            .map(|(i, _)| i).collect();
        assert_eq!(across.len(), 4);
        let kept = if count == 4 { across } else { vec![*across.iter().find(|&&i| record.edges[i].vertices.iter()
            .all(|&v| record.vertices[v as usize].point[2].abs() < 1e-12)).unwrap()] };
        summarize(key, &merge_faces(body, &order, &kept)?)?;
    }

    let pair = boolean(make_box([0.; 3], [1.; 3])?, make_box([1., 0., 0.], [1.; 3])?, BooleanOp::Union)?.unwrap();
    let (_, order) = pair.to_record()?;
    summarize("union", &merge_faces(pair, &order, &[])?)?;
    let separate = make_box([4., 0., 0.], [1.; 3])?;
    let split = cut()?;
    let compound = gather(&[&split, &separate])?;
    let (_, order) = compound.to_record()?;
    summarize("disjoint", &merge_faces(compound, &order, &[])?)?;
    let body = make_box([0.; 3], [1.; 3])?;
    let (_, order) = body.to_record()?;
    println!("invalid\t{}", u8::from(matches!(merge_faces(body, &order, &[99]), Err(Error::Argument))));

    for (key, keep) in [("cylinder-merged", false), ("cylinder-kept", true)] {
        let body = imprint(make_cylinder([0.; 3], 2., 2.)?, make_box([-3., -3., 1.], [6., 6., 2.])?)?.0;
        if !keep { summarize("cylinder-imprinted", &body)?; }
        let (record, order) = body.to_record()?;
        let rims: Vec<_> = record.edges.iter().enumerate().filter(|(_, edge)| edge.vertices.iter()
            .all(|&id| (record.vertices[id as usize].point[2] - 1.).abs() < 1e-10)).map(|(index, _)| index).collect();
        summarize(key, &merge_faces(body, &order, if keep { &rims } else { &[] })?)?;
    }
    Ok(())
}

fn summarize(name: &str, body: &Body) -> Result<(), Box<dyn StdError>> {
    let [f, e, v] = body.counts()?;
    println!("{name}\t{f}\t{e}\t{v}\t{:.17e}", body.volume(1e-8)?);
    Ok(())
}
