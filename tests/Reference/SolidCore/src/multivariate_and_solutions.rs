// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays regressions in geom/local_solve_nd.rs and geom/solution_array.rs.

use std::error::Error;

use solidcore::{
    error::{Result, SolidError},
    geom::{
        extent1d::{Extent1d, ExtentNd},
        local_solve_nd::{compute_jacobian, EvalNFunctions, LocalSolveNd},
        matrix::Matrix,
        solution_array::{ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType, SortKey},
    },
};

use super::conical_apex_and_torus_offset::emit;

pub fn run() -> std::result::Result<(), Box<dyn Error>> {
    solve_observations()?;
    stencil_observations()?;
    solution_observations()?;
    Ok(())
}

#[derive(Clone, Copy)]
enum System {
    Cubic,
    CubicDifference,
    Singular,
    InitialRefused,
    Scaled,
    Bounded { reject_scaled: bool },
    ReplayRefused,
}

struct Evaluator {
    system: System,
    calls: usize,
}

impl EvalNFunctions for Evaluator {
    fn evaluate(&mut self, x: &[f64], f: &mut [f64], jacobian: Option<&mut Matrix>) -> Result<bool> {
        self.calls += 1;
        let p = x[0];
        let q = x.get(1).copied().unwrap_or(0.);
        if matches!(self.system, System::InitialRefused)
            || matches!(self.system, System::ReplayRefused) && self.calls == 4
            || matches!(self.system, System::Bounded { reject_scaled } if p == 1. && (q < 0.25) == reject_scaled)
        {
            f.fill(0.);
            return Err(SolidError::InvalidInput {
                operation: "multivariate-parity",
                reason: "the test evaluator declined this point",
            });
        }

        let partials: &[f64] = match self.system {
            System::Cubic | System::CubicDifference => {
                f[0] = -1. + 4. * p + q + 0.5 * p * p * p;
                f[1] = -2. + p + 3. * q + 0.25 * q * q * q;
                &[4. + 1.5 * p * p, 1., 1., 3. + 0.75 * q * q]
            }
            System::Singular => {
                f.copy_from_slice(&[p + q - 1., -2.]);
                &[1., 1., 0., 0.]
            }
            System::Scaled => {
                f.copy_from_slice(&[p * p - 1., q - 4.]);
                &[2. * p, 0., 0., 1.]
            }
            System::Bounded { .. } => {
                f.copy_from_slice(&[p - 3., q - 0.5]);
                &[1., 0., 0., 1.]
            }
            System::ReplayRefused => {
                f[0] = p * p * p - 2. * p + 2.;
                &[3. * p * p - 2.]
            }
            System::InitialRefused => unreachable!(),
        };
        if let Some(j) = jacobian {
            if matches!(self.system, System::CubicDifference) {
                compute_jacobian(self, &mut x.to_vec(), f, j, None)?;
            } else {
                for (i, &value) in partials.iter().enumerate() {
                    j.set_at(i / x.len(), i % x.len(), value)?;
                }
            }
        }
        Ok(false)
    }
}

fn solve_observations() -> Result<()> {
    let square = bounds(&[(0., 1.), (0., 1.)]);
    let rectangle = bounds(&[(0., 1.5), (0., 1.)]);
    for (name, system, limits, start, max_iterations, accuracy) in [
        ("cubic-analytic", System::Cubic, None, &[0., 0.][..], 100, 1e-6),
        ("cubic-difference", System::CubicDifference, None, &[0., 0.][..], 100, 1e-6),
        ("singular-jacobian", System::Singular, None, &[0., 0.][..], 100, 1e-6),
        ("initial-refused", System::InitialRefused, None, &[1., 2.][..], 100, 1e-12),
        ("scaled-jacobian", System::Scaled, Some(&rectangle), &[0.5, 0.][..], 2, 1e-12),
        ("scaled-refused", System::Bounded { reject_scaled: true }, Some(&square), &[0., 0.][..], 100, 1e-12),
        ("clamped-refused", System::Bounded { reject_scaled: false }, Some(&square), &[0., 0.][..], 100, 1e-12),
        ("replay-refused", System::ReplayRefused, None, &[0.][..], 2, 1.5),
    ] {
        let mut evaluator = Evaluator { system, calls: 0 };
        let mut solver = LocalSolveNd::new(&mut evaluator, limits, None);
        solver.set_maximum_iterations(max_iterations);
        let result = solver.solve_it(start, accuracy)?;
        let mut row = vec![flag(result.found), f64::from(solver.termination_reason().code()),
            solver.current_iteration() as f64, solver.evaluator().calls as f64];
        row.extend(result.x);
        emit(name, row);
    }
    Ok(())
}

fn bounds(extents: &[(f64, f64)]) -> ExtentNd {
    let mut result = ExtentNd::new(extents.len());
    for (i, &(min, max)) in extents.iter().enumerate() {
        *result.get_mut(i).unwrap() = Extent1d::from_min_max(min, max);
    }
    result
}

fn stencil_observations() -> Result<()> {
    let mut evaluator = Evaluator { system: System::Cubic, calls: 0 };
    let unit = Extent1d::from_min_max(0., 1.);
    let fixed = Extent1d::from_min_max(0., 0.);
    for (name, limits) in [
        ("jacobian-centered", None),
        ("jacobian-one-sided", Some([unit, unit])),
        ("jacobian-no-spacing", Some([unit, fixed])),
    ] {
        let mut matrix = Matrix::from_row_major(2, 2, vec![7.; 4])?;
        let mut point = [0.25, 0.];
        let computed = compute_jacobian(&mut evaluator, &mut point, &[0.; 2], &mut matrix, limits.as_ref().map(|x| &x[..]));
        let mut row = vec![flag(computed.is_ok())];
        row.extend(matrix.as_slice());
        row.extend(point);
        emit(name, row);
    }
    let domain = bounds(&[(0., 1.), (-2., 2.), (0., 1.)]);
    let mut values = Vec::new();
    let mut hits = vec![1, 2, 3];
    let changed = domain.clamp_vector(&[-0.5, 6.5, 1. + 5e-13], Some(&[false, true, false]), &mut values, Some(&mut hits))?;
    let mut row = vec![flag(changed)];
    row.extend(values);
    row.extend(hits.into_iter().map(|n| n as f64));
    emit("clamp-periodic", row);
    Ok(())
}

#[derive(Clone, Copy, PartialEq)]
struct CurveHandle(u32);

impl SolutionObject for CurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(Extent1d::from_min_max(0., 10.))
    }
}

fn point(value: f64, parameters: &[f64]) -> Solution<CurveHandle> {
    let mut result = Solution::new();
    result.solution_type = SolutionType::SingleValue;
    result.num_variables = parameters.len();
    result.start.solution_value = value;
    for (i, &parameter) in parameters.iter().enumerate() {
        *result.start.param_mut(i).unwrap() = parameter;
    }
    result
}

fn solution_observations() -> Result<()> {
    sorted("sort-value", &[(3., &[3.]), (1., &[1.]), (2., &[2.]), (5., &[5.]),
        (2. + 1e-7, &[2.]), (1e20, &[0.])], SortKey::BySolutionValue)?;
    sorted("sort-parameters", &[(0., &[1., 5.]), (0., &[1., 2.]), (0., &[0.5, 9.]),
        (0., &[1., 3.])], SortKey::ByAllParameters)?;
    sorted("sort-tie", &[(1., &[2.]), (1., &[1.]), (0.5, &[9.])], SortKey::ByValueWithParameter)?;
    sorted("sort-replace", &[(4e-8, &[1.]), (2e-8, &[1.])], SortKey::ByFirstParameter)?;

    let mut range = point(0., &[2., 1., 3.]);
    range.solution_type = SolutionType::RangeOfValues;
    for (i, parameter) in [1., 2., 3.].into_iter().enumerate() {
        *range.end.param_mut(i)? = parameter;
    }
    let mut row = Vec::new();
    for p in [[3., 0., 3.], [2., 1., 3.], [1.5, 1.5, 3.], [1., 2., 3.], [0.5, 2.5, 3.],
        [1.5, 1.5, 4.], [2., 2., 3.], [2., 1.5, 3.], [1.5, 1., 3.]]
    {
        row.push(f64::from(range.classify_solution_end(&point(0., &p), true)?.code()));
    }
    row.push(f64::from(range.classify_solution_end(&range, false)?.code()));
    emit("classify-range", row);

    let sample = point(0., &[1., 2.]);
    let mut row = Vec::new();
    for p in [[1., 2.], [0.5, 2.], [1.5, 2.], [1., 3.]] {
        row.push(f64::from(sample.classify_solution_end(&point(0., &p), true)?.code()));
    }
    row.push(f64::from(sample.classify_solution_end(&point(1., &[1., 2.]), true)?.code()));
    emit("classify-point", row);

    let bound = |id, value, parameter| {
        let mut result = point(value, &[parameter]);
        result.num_objects = 1;
        result.objects[0] = Some(CurveHandle(id));
        result
    };
    let (a, b, c, d) = (bound(1, 4e-8, 2.), bound(1, 2e-8, 2.0005), bound(1, 0., 2.0015), bound(2, 0., 2.));
    let mut list = SolutionArray::new();
    list.add_sorted_solution(&a, SortKey::ByFirstParameter)?;
    let duplicate = list.add_sorted_solution(&b, SortKey::ByFirstParameter)?.is_none();
    emit("bound-duplicate", [flag(a.is_equal(&b)?), flag(a.is_equal(&c)?), flag(a.is_equal(&d)?),
        flag(duplicate), list.at(0)?.start.param(0)?, list.at(0)?.start.solution_value]);
    Ok(())
}

fn sorted(name: &str, inputs: &[(f64, &[f64])], key: SortKey) -> Result<()> {
    let mut list = SolutionArray::new();
    let mut row = Vec::new();
    for &(value, parameters) in inputs {
        let index = list.add_sorted_solution(&point(value, parameters), key)?;
        row.push(index.map_or(-1., |i| i as f64));
    }
    for item in list.as_slice() {
        row.extend([item.start.solution_value, item.start.param(0)?, item.start.param(1)?]);
    }
    emit(name, row);
    Ok(())
}

fn flag(value: bool) -> f64 {
    if value { 1. } else { 0. }
}
