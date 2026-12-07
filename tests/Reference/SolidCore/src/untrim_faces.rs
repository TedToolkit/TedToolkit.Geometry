use std::{path::Path, result::Result};

use solidcore::kernel::UpstreamFixes;
use solidcore_ops::{Body, Error, untrim::{Holes, untrim_face}};

pub(super) fn run(input: &Path) {
    solidcore_ops::session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied()).unwrap();
    let (sheet, sheet_order) = read(input, "cov-untrim-sheet-hole-in-place", "b1");
    let (block, block_order) = read(input, "cov-untrim-solid-top-face-copied-out", "b12");
    let (cylinder, cylinder_order) = read(input, "cov-untrim-cylinder-sheet-hole-in-place", "b10");
    for (name, body, order, holes, outer, in_place) in [
        ("sheet-all", &sheet, &sheet_order, Holes::All, false, true),
        ("sheet-selected", &sheet, &sheet_order, Holes::Along(&[4]), false, false),
        ("sheet-outer-kept", &sheet, &sheet_order, Holes::Along(&[]), true, true),
        ("sheet-outer-all", &sheet, &sheet_order, Holes::All, true, true),
        ("block-isolated", &block, &block_order, Holes::All, false, false),
        ("block-outer-kept", &block, &block_order, Holes::Along(&[]), true, false),
        ("block-shared-refused", &block, &block_order, Holes::All, false, true),
        ("cylinder-window", &cylinder, &cylinder_order, Holes::All, false, true),
        ("sheet-empty-refused", &sheet, &sheet_order, Holes::Along(&[]), false, false),
        ("sheet-outer-edge-refused", &sheet, &sheet_order, Holes::Along(&[0]), false, false),
        ("block-outer-all", &block, &block_order, Holes::All, true, false),
    ] {
        let before = metric(body).unwrap();
        let mut values = match untrim_face(body, order, 0, holes, outer, in_place) {
            Ok(result) => {
                let mut values = vec![0.];
                values.extend(metric(&result).unwrap());
                values
            }
            Err(Error::Argument) => vec![1.],
            Err(Error::Unsupported(_)) => vec![2.],
            Err(err) => panic!("untrim {name}: {err:?}"),
        };
        assert_eq!(before, metric(body).unwrap());
        values.extend(before);
        super::row(&format!("untrim-{name}"), values);
    }
}

fn read(input: &Path, fixture: &str, body: &str) -> (Body, solidcore_convert::brep::Order) {
    let file = std::fs::File::open(input.join(format!("{fixture}.json"))).unwrap();
    let mut records: serde_json::Map<String, serde_json::Value> = serde_json::from_reader(file).unwrap();
    let record = serde_json::from_value(records.remove(body).unwrap()).unwrap();
    Body::from_record(&record, true).unwrap()
}

fn metric(body: &Body) -> Result<[f64; 4], Error> {
    let [f, e, v] = body.counts()?;
    Ok([f as f64, e as f64, v as f64, body.area(1e-8)?])
}
