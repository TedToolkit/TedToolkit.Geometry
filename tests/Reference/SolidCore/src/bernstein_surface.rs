// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the tensor-product regressions in offset/construction/bernstein.rs.

use std::error::Error;
use solidcore::offset::construction::bernstein::{
    Bernstein2, Binomials, MAX_DEGREE, cross, deriv_u3, deriv_v3, dot, eval3, mul3, restrict3, sub3,
};
use super::conical_apex_and_torus_offset::emit;

pub fn run() -> Result<(), Box<dyn Error>> {
    let b = Binomials::new();
    let p = poly(2, 1, |i, j| i as f64 * 1.5 - j as f64 + 0.25)?;
    let q = poly(1, 3, |i, j| ((i + 2 * j) as f64).sin())?;
    let pq = p.mul(&q, &b)?;
    let elevated = p.elevate(4, 3, &b)?;
    let combined = p.add_scaled(&q, -0.7, &b)?;
    let (lu, ru) = pq.split_u(0.3);
    let (lv, rv) = pq.split_v(0.4);
    let crop = pq.restrict(0.1, 0.6, 0.2, 0.9);
    emit("product-controls", pq.coefficients().iter().copied());
    emit("product-bounds", [pq.min_coefficient(), pq.max_coefficient(), pq.max_abs_coefficient()]);
    emit("elevation-controls", elevated.coefficients().iter().copied());
    emit("sum-controls", combined.coefficients().iter().copied());
    let ordered_a = Bernstein2::new(2, 2, vec![0.25, -0.5, 1.75, -0.75, 0.625, 4.0, 1.25, 0.875, -1.5])?;
    let ordered_b = Bernstein2::new(2, 2, vec![1.625, 0.375, 0.75, -0.25, 1.875, -1.25, -2.5, 0.75, 1.375])?;
    let ordered_product = ordered_a.mul(&ordered_b, &b)?;
    emit("ordered-product", ordered_product.coefficients().iter().copied());
    emit("ordered-evaluation", [ordered_a.eval(0.3, 0.4), ordered_b.eval(0.6, 0.8), ordered_product.eval(0.2, 0.65)]);
    emit("ordered-split", ordered_a.split_v(0.3).1.coefficients().iter().copied());
    let du = pq.deriv_u();
    let dv = pq.deriv_v();
    let at = [0., 0.2, 0.5, 0.7, 1.];
    let mut square = vec![];
    for u in at {
        for v in at {
            square.extend([&pq, &du, &dv, &lu, &ru, &lv, &rv, &crop].map(|s| s.eval(u, v)));
        }
    }
    emit("square-samples", square);
    let k = Bernstein2::constant(2.5);
    let wide = poly(0, MAX_DEGREE, |_, j| 1. + 0.01 * j as f64)?;
    let tall = poly(MAX_DEGREE, 0, |i, _| 1. - 0.01 * i as f64)?;
    emit("extreme-degrees", [&k, &wide, &tall].into_iter().flat_map(|s| {
        let rect = s.restrict(0.1, 0.9, 0.2, 0.8);
        at.map(|x| rect.eval(x, 1.-x))
    }));
    emit("invalid", [
        f64::from(Bernstein2::new(1, 1, vec![0.; 3]).is_err()),
        f64::from(Bernstein2::new(MAX_DEGREE + 1, 0, vec![]).is_err()),
        f64::from(tall.mul(&poly(1, 0, |_, _| 1.)?, &b).is_err()),
    ]);
    let first = [p.clone(), q.clone(), k.clone()];
    let second = [q, k, p];
    let d = dot(&first, &second, &b)?;
    let c = cross(&first, &second, &b)?;
    let sub = sub3(&first, &second, &b)?;
    let scale = mul3(&first, &d, &b)?;
    let u = deriv_u3(&first);
    let v = deriv_v3(&first);
    let restricted = restrict3(&first, 0.1, 0.6, 0.2, 0.9);
    let mut vector = vec![];
    for x in at {
        vector.push(d.eval(x, 1. - x));
        for field in [&c, &sub, &scale, &u, &v, &restricted] {
            let p = eval3(field, x, 1. - x);
            vector.extend([p.x, p.y, p.z]);
        }
    }
    emit("vector", vector);
    Ok(())
}

fn poly(du: usize, dv: usize, f: impl Fn(usize, usize) -> f64) -> solidcore::Result<Bernstein2> {
    let mut controls = vec![];
    for i in 0..=du {
        for j in 0..=dv {
            controls.push(f(i, j));
        }
    }
    Bernstein2::new(du, dv, controls)
}
