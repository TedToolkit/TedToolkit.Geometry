use solidcore_ops::{Body, sweep::{Curve, LoftEnd, loft_with_ends}};
use std::error::Error;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let stacked = [square(0., 0., 10., 0.), square(0., 0., 10., 7.)];
    let shifted = [square(0., 0., 10., 0.), square(6., 0., 10., 8.)];
    let square_end = |weight| LoftEnd::Square { weight };
    emit_body("skin-stacked", &loft_with_ends(&stacked, true, [square_end(1.); 2])?)?;
    emit_body("skin-shifted", &loft_with_ends(&shifted, true, [square_end(1.2), square_end(0.6)])?)?;
    emit_body("skin-start", &loft_with_ends(&shifted, true, [square_end(0.8), LoftEnd::Free])?)?;
    emit_body("skin-end", &loft_with_ends(&shifted, true, [LoftEnd::Free, square_end(0.8)])?)?;
    emit("skin-sheet", &[loft_with_ends(&shifted, false, [square_end(1.2), square_end(0.6)])?.area(1e-8)?]);

    let frame = |z| {
        let mut curves = square(0., 0., 10., z);
        let hole = [[3., 3., z], [3., 7., z], [7., 7., z], [7., 3., z]];
        curves.extend((0..4).map(|i| Curve::Line { start: hole[i], end: hole[(i + 1) % 4] }));
        curves
    };
    emit_body("skin-hollow", &loft_with_ends(&[frame(0.), frame(7.)], true, [square_end(1.); 2])?)?;
    let ring = |z| vec![Curve::Arc {
        center: [0., 0., z], axis: [0., 0., 1.], reference: [1., 0., 0.], radius: 5., start: 0., end: std::f64::consts::TAU,
    }];
    emit_body("skin-cylinder", &loft_with_ends(&[ring(0.), ring(5.), ring(12.)], true, [square_end(1.); 2])?)?;

    let beside = [square(0., 0., 10., 0.), square(20., 0., 10., 0.)];
    emit("skin-refusals", &[
        flag(loft_with_ends(&stacked, true, [LoftEnd::Free; 2]).is_err()),
        flag(loft_with_ends(&stacked, true, [square_end(0.), LoftEnd::Free]).is_err()),
        flag(loft_with_ends(&beside, true, [square_end(1.), LoftEnd::Free]).is_err()),
    ]);
    Ok(())
}

fn square(x: f64, y: f64, d: f64, z: f64) -> Vec<Curve> {
    let ps = [[x, y, z], [x + d, y, z], [x + d, y + d, z], [x, y + d, z]];
    (0..4).map(|i| Curve::Line { start: ps[i], end: ps[(i + 1) % 4] }).collect()
}

pub(super) fn emit_body(key: &str, body: &Body) -> Result<(), Box<dyn Error>> {
    let p = body.mass_properties(1e-8)?;
    let (record, _) = body.to_record()?;
    emit(key, &[p.volume, p.area, p.centroid[0], p.centroid[1], p.centroid[2], record.faces.len() as f64]);
    Ok(())
}

fn flag(value: bool) -> f64 { f64::from(u8::from(value)) }

fn emit(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
