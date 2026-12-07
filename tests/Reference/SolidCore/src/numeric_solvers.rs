// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures the fixtures in geom/matrix.rs and exercises geom/local_solve1d.rs.

use std::error::Error;

use solidcore::{
    error::{Result, SolidError},
    geom::{
        extent1d::Extent1d,
        local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d},
        matrix::Matrix,
    },
};

use super::conical_apex_and_torus_offset::emit;

pub fn run() -> std::result::Result<(), Box<dyn Error>> {
    matrix_observations()?;
    scalar_observations()?;
    Ok(())
}

fn matrix_observations() -> Result<()> {
    for (name, a, b) in [
        ("lu-regular", &[1., 2., 2., 2.][..], &[4., 6.][..]),
        ("lu-pivot-replacement", &[1., 1., 2., 2.][..], &[4., 6.][..]),
        ("lu-three", &[1., 1., 2., 2., 4., -3., 3., 6., -5.][..], &[9., 1., 0.][..]),
    ] {
        let a = Matrix::from_row_major(b.len(), b.len(), a.to_vec())?;
        let solved = a.solve_linear_system(b)?;
        let mut row = vec![if solved.near_singular { 1. } else { 0. }];
        row.extend(solved.x);
        emit(name, row);
    }

    let mut a = Matrix::from_row_major(3, 3, vec![4., 1., 2., 1., 7., -1., 2., -1., 3.])?;
    let eig = a.eigen_system_jacobi()?;
    let mut row = vec![eig.rotations as f64];
    row.extend(eig.values);
    row.extend(eig.vectors.as_slice());
    emit("eigensystem", row);

    let mut a = Matrix::from_row_major(4, 2, vec![2., 1., 1., -1., 4., 2., 3., 5.])?;
    let (mut values, _) = a.sv_decompose()?;
    values.sort_by(f64::total_cmp);
    emit("svd", values);
    Ok(())
}

struct Formula {
    evaluate: fn(f64) -> (f64, f64),
    refuse_zero: bool,
}

impl EvalFunction for Formula {
    fn evaluate(&mut self, parameter: f64, out: &mut FunctionValue, _: bool) -> Result<()> {
        if self.refuse_zero && parameter == 0. {
            return Err(SolidError::InvalidInput {
                operation: "numeric-solvers",
                reason: "endpoint is outside the evaluator",
            });
        }
        let (f, f_prime) = (self.evaluate)(parameter);
        *out = FunctionValue { f, f_prime, found_answer: false };
        Ok(())
    }
}

fn scalar_observations() -> Result<()> {
    for (name, mut solver, mut formula, start) in [
        ("newton", LocalSolve1d::new(), Formula {
            evaluate: |t| (t * t - 2., 2. * t), refuse_zero: false,
        }, 1.),
        ("newton-retry", LocalSolve1d::with_interval(Extent1d::from_min_max(0., 2.), false), Formula {
            evaluate: |t| (t - 0.7, 1.), refuse_zero: true,
        }, 0.),
        ("newton-periodic", LocalSolve1d::with_interval(Extent1d::from_min_max(0., std::f64::consts::TAU), true),
         Formula { evaluate: |t| ((t + 0.1).sin(), (t + 0.1).cos()), refuse_zero: false }, 0.01),
    ] {
        let result = solver.solve_it(&mut formula, start, 1e-11)?;
        emit(name, [if result.found { 1. } else { 0. }, result.t, (formula.evaluate)(result.t).0]);
    }

    let solver = LocalSolve1d::new();
    let (t, f) = solver.solve_by_bisection(&mut Formula {
        evaluate: |t| (2. - t * t, -2. * t), refuse_zero: false,
    }, 64, 2., 1., -2., 1.)?;
    emit("bisection", [t, f]);
    for (name, maximize) in [("brent-min", false), ("brent-max", true)] {
        let mut formula = Formula {
            evaluate: if maximize {
                |t| (3. - (t - 0.4).powi(2), -2. * (t - 0.4))
            } else {
                |t| ((t - 0.4).powi(2) - 3., 2. * (t - 0.4))
            },
            refuse_zero: false,
        };
        let (t, f) = solver.solve_by_brent(&mut formula, -1., 0.2, 2., 1e-10, maximize)?;
        emit(name, [t, f, (formula.evaluate)(t).0]);
    }
    Ok(())
}
