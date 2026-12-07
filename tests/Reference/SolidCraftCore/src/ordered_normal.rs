// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_ops::ordered_solve::{Band, Failure, MAX_SHARED_UNKNOWNS, Normal};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn main() {
    factor_and_storage();
    blocks();
    refusals();
}

fn factor_and_storage() {
    let rhs = vec![2., 4., 6., 8., 10., 12., 14., 25.];
    let mut band = Band::new(8, 1).unwrap();
    let mut narrow = Normal::new(8, 1).unwrap();
    let mut dense = Normal::new(8, 2).unwrap();
    for r in 0usize..8 {
        for c in 0usize..8 {
            let value = match r.abs_diff(c) { 0 => 4., 1 => -1., _ => 0. };
            band.add(r, c, value);
            narrow.add(r, c, value);
            dense.add(r, c, value);
        }
    }
    band.add(4, 3, 99.);
    band.add(0, 2, 99.);
    let factor = band.factor_rows().unwrap();
    row("band", factor.substitute(rhs.clone()).unwrap());
    row("band-reuse", factor.substitute(rhs.iter().map(|x| -2. * x).collect()).unwrap());
    row("normal-narrow", narrow.solve(rhs.clone()).unwrap());
    row("normal-dense-threshold", dense.solve(rhs).unwrap());
    row("empty-band", Band::new(0, 0).unwrap().solve(vec![]).unwrap());
    row("empty-dense", Normal::new(0, 0).unwrap().solve(vec![]).unwrap());
}

fn blocks() {
    for (key, cross, cancel) in [("schur", false, false), ("promoted", true, false), ("cancelled", true, true)] {
        let mut matrix = Normal::blocks(vec![Some(9), Some(9), None, Some(2), Some(2)]).unwrap();
        for r in 0usize..5 {
            for c in 0usize..5 {
                let linked = cross && matches!((r, c), (1, 3) | (3, 1));
                let value = match r.abs_diff(c) { 0 => 4., 1 => -1., _ if linked => 0.25, _ => 0. };
                matrix.add(r, c, value);
                if linked && cancel {
                    matrix.add(r, c, -0.25);
                }
            }
        }
        let rhs = if cross && !cancel { vec![6., -8.75, 1., 12., -7.] } else { vec![6., -9.5, 1., 12.5, -7.] };
        row(key, matrix.solve(rhs).unwrap());
    }

    let mut disjoint = Normal::blocks(vec![Some(4), Some(17999), Some(4)]).unwrap();
    for (r, c, value) in [(0, 0, 6.), (1, 1, 4.), (2, 2, 3.), (0, 2, 1.), (2, 0, 1.)] {
        disjoint.add(r, c, value);
    }
    row("no-shared", disjoint.solve(vec![8., -8., 7.]).unwrap());
    let mut dense_only = Normal::blocks(vec![None, None]).unwrap();
    for (r, c, value) in [(0, 0, 5.), (1, 1, 4.), (0, 1, -1.), (1, 0, -1.)] {
        dense_only.add(r, c, value);
    }
    row("all-shared", dense_only.solve(vec![3., 7.]).unwrap());
    row("empty-blocks", Normal::blocks(vec![]).unwrap().solve(vec![]).unwrap());
}

fn refusals() {
    let mut band = Band::new(1, 0).unwrap();
    band.add(0, 0, 1.);
    let mut dense = Normal::new(1, 1).unwrap();
    dense.add(0, 0, 1.);
    let mut malformed = Normal::blocks(vec![None]).unwrap();
    malformed.add(usize::MAX, 0, 1.);
    let mut overflow = Normal::blocks(vec![Some(0), None]).unwrap();
    for (r, c, value) in [(0, 0, 1e-300), (0, 1, 1e-160), (1, 0, 1e-160), (1, 1, 1.)] {
        overflow.add(r, c, value);
    }
    let given = MAX_SHARED_UNKNOWNS + 1;
    row("refusals", [
        Band::new(usize::MAX, 0).err() == Some(Failure::TooLarge),
        Band::new(1, usize::MAX).err() == Some(Failure::InvalidShape),
        Normal::blocks(vec![Some(18000)]).err() == Some(Failure::InvalidShape),
        Band::new(1, 0).unwrap().solve(vec![0.]).unwrap_err() == Failure::FitSingular,
        Normal::new(2, 1).unwrap().solve(vec![0.; 2]).unwrap_err() == Failure::PatchSingular,
        band.clone().solve(vec![]).unwrap_err() == Failure::InvalidShape,
        band.solve(vec![f64::NAN]).unwrap_err() == Failure::FitNonFinite,
        dense.solve(vec![f64::NAN]).unwrap_err() == Failure::PatchNonFinite,
        malformed.solve(vec![0.]).unwrap_err() == Failure::InvalidShape,
        Normal::blocks(vec![None; given]).unwrap().solve(vec![0.; given]).unwrap_err() == Failure::SharedLimit { given },
        overflow.solve(vec![0., 1e200]).unwrap_err() == Failure::BlocksNonFinite,
    ].map(f64::from));
}
