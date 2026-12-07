// Parent types and operations used by the pinned private setback modules.
use solidcore::blend::blend_setback::Face;
use solidcore::math::Point3;
use solidcore::{Result, SolidError};

#[allow(dead_code)] // The determinant is reached through its cached production call sites.
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore/src/blend/blend_setback/certify.rs"]
mod certify;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore/src/blend/blend_setback/convexity.rs"]
mod convexity;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore/src/blend/blend_setback/qp.rs"]
mod qp;

#[path = "setback_certificate.rs"]
mod certificate_fixture;
#[path = "setback_qp.rs"]
mod qp_fixture;
#[path = "setback_sectors.rs"]
mod sector_fixture;

pub(super) use certificate_fixture::run as certificate;
pub(super) use qp_fixture::run as quadratic_program;
pub(super) use sector_fixture::run as sectors;

fn sm_err() -> SolidError {
    SolidError::invalid_input("setback-reference", "invalid pinned setback input")
}

fn el<T: Copy>(values: &[T], index: usize) -> Result<T> {
    Ok(*el_ref(values, index)?)
}

fn el_mut<T>(values: &mut [T], index: usize) -> Result<&mut T> {
    values.get_mut(index).ok_or_else(sm_err)
}

fn el_ref<T>(values: &[T], index: usize) -> Result<&T> {
    values.get(index).ok_or_else(sm_err)
}

fn smax(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

fn smin(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

#[derive(Debug, Clone, Default)]
pub(crate) struct Tensor {
    p: usize,
    q: usize,
    c: Vec<f64>,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct Net {
    p: usize,
    q: usize,
    pts: Vec<[f64; 4]>,
}

fn euclid(h: &[f64; 4]) -> Point3 {
    Point3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3])
}

fn binomial(n: usize, k: usize) -> Result<f64> {
    let mut value = 1.;
    for i in 1..=k {
        let top = (n + i).checked_sub(k).ok_or_else(sm_err)?;
        value = value * top as f64 / i as f64;
    }
    Ok(value)
}

fn tensor_elevate(a: &Tensor, lp: usize, lq: usize) -> Result<Tensor> {
    let mut columns = vec![0.; (lp + 1) * (a.q + 1)];
    for j in 0..=a.q {
        let input = (0..=a.p).map(|i| a.c[i * (a.q + 1) + j]).collect();
        let raised = bern_elevate(input, lp);
        for (i, coefficient) in raised.into_iter().enumerate() {
            columns[i * (a.q + 1) + j] = coefficient;
        }
    }
    let mut c = Vec::with_capacity((lp + 1) * (lq + 1));
    for row in columns.chunks_exact(a.q + 1) {
        c.extend(bern_elevate(row.to_vec(), lq));
    }
    Ok(Tensor { p: lp, q: lq, c })
}

fn bern_elevate(mut a: Vec<f64>, degree: usize) -> Vec<f64> {
    while a.len() <= degree {
        let n = a.len();
        let mut next = vec![0.; n + 1];
        next[0] = a[0];
        next[n] = a[n - 1];
        for i in 1..n {
            let alpha = i as f64 / n as f64;
            next[i] = alpha * a[i - 1] + (1. - alpha) * a[i];
        }
        a = next;
    }
    a
}
