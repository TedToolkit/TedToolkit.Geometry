// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the blind embedded estimate and WR-94 regressions from mass/integrator.rs.

use solidcore::mass::integrator::{OdeIntegrator, OdeOptions, integrate, integrate_rounded_with_kernel};
use solidcore::Kernel;
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let nodes: [f64; 6] = [0., 0.2, 0.3, 0.6, 1., 0.875];
    let weights = [
        37. / 378. - 2825. / 27648., 0.,
        250. / 621. - 18575. / 48384., 125. / 594. - 13525. / 55296.,
        -277. / 14336., 512. / 1771. - 0.25,
    ];
    let monomial = |power| weights.iter().zip(nodes).map(|(w, c)| w * c.powi(power)).sum::<f64>();
    let a = -monomial(5) / monomial(4);
    let exact = 1. / 6. + a / 5.;
    print!("blind-embedded\t{a:.17e}\t{exact:.17e}");
    for quadrature in [false, true] {
        let mut answer = [0.];
        let steps = OdeIntegrator::default().integrate(&mut answer, 0., 1., OdeOptions {
            accuracy: 1e-6, initial_step: 1., minimum_step: 0., scale: Some(&[1.]),
            quadrature, rounding: None, rate: None,
        }, |t, _, dy| {
            dy[0] = t.powi(5) + a * t.powi(4);
            Ok(())
        })?;
        print!("\t{:.17e}\t{}\t{}", answer[0], steps.good, steps.reduced);
    }
    println!();

    let forward = integrate(0., 1., 1e-10, |t| Ok(t.exp()))?;
    let reverse = integrate(1., 0., 1e-10, |t| Ok(t.exp()))?;
    let constant = integrate(-5., 5., 1e-10, |_| Ok(2.5))?;
    println!("scalar\t{forward:.17e}\t{reverse:.17e}\t{constant:.17e}");

    let short = integrate(2., 2. + 0.5e-12, 0., |_| panic!("Short interval evaluated"))?;
    let tolerance_refused = integrate(0., 1., 0., |_| Ok(1.)).is_err();
    let sample_refused = integrate(0., 1., 1e-6, |t| Ok(if t >= 0.5 { f64::NAN } else { t })).is_err();
    println!("short-and-errors\t{short:.17e}\t{}\t{}", u8::from(tolerance_refused), u8::from(sample_refused));
    error_budgets()?;
    exact_endpoints()?;
    Ok(())
}

fn error_budgets() -> Result<(), Box<dyn Error>> {
    let mut values = [0., 0.];
    for (name, start, end) in [("rate-forward", 0., 1.), ("rate-reverse", 1., 0.)] {
        let counts = OdeIntegrator::default().integrate(&mut values, start, end, OdeOptions {
            accuracy: 1e-8, initial_step: 0.5, minimum_step: 0., scale: None,
            quadrature: true, rounding: None, rate: Some(0.2),
        }, |t, _, dy| {
            dy[0] = t.powi(4);
            dy[1] = -2. * dy[0];
            Ok(())
        })?;
        println!("{name}\t{:.17e}\t{:.17e}\t{}\t{}", values[0], values[1], counts.good, counts.reduced);
    }
    let kernel = Kernel::default();
    let accuracy = 1e-9;
    let mut sum = 0.;
    for i in 0..8 {
        let start = (i as f64) * 0.5;
        sum += integrate_rounded_with_kernel(&kernel, start, start + 0.5, accuracy / 2., Some(0.),
            Some((4.0_f64.exp() - 1.) / 4.), |t| Ok(t.exp()))?;
    }
    println!("rate-partitioned\t{sum:.17e}");

    for (name, initial_step, rounding) in [("rounding-payable", 0.001, 1e-10), ("rounding-refused", 1., 0.1)] {
        let mut value = [123.];
        let mut samples = 0;
        let result = OdeIntegrator::default().integrate(&mut value, 0., 1., OdeOptions {
            accuracy: 1e-8, initial_step, minimum_step: 0., scale: None,
            quadrature: true, rounding: Some(&[rounding]), rate: None,
        }, |t, _, dy| {
            samples += 1;
            dy[0] = t.powi(4);
            Ok(())
        });
        let (good, reduced) = result.as_ref().map_or((0, 0), |counts| (counts.good, counts.reduced));
        println!("{name}\t{}\t{:.17e}\t{samples}\t{good}\t{reduced}", u8::from(result.is_ok()), value[0]);
    }

    let mut rejected = 0;
    let base = OdeOptions {
        accuracy: 1e-6, initial_step: 0.1, minimum_step: 0., scale: None,
        quadrature: true, rounding: None, rate: None,
    };
    for options in [
        OdeOptions { rate: Some(-1.), ..base },
        OdeOptions { rate: Some(f64::NAN), ..base },
        OdeOptions { rate: Some(f64::INFINITY), ..base },
        OdeOptions { rounding: Some(&[f64::NAN]), ..base },
        OdeOptions { rounding: Some(&[-1.]), ..base },
        OdeOptions { rounding: Some(&[0., 0.]), ..base },
    ] {
        let mut value = [123.];
        let result = OdeIntegrator::default().integrate(&mut value, 0., 1., options, |_, _, _| {
            panic!("Invalid controls evaluated a derivative")
        });
        if result.is_err() && value[0] == 123. {
            rejected += 1;
        }
    }
    println!("invalid-budget-controls\t{rejected}");
    Ok(())
}

fn exact_endpoints() -> Result<(), Box<dyn Error>> {
    for (name, start, end) in [("last-node-forward", -0.1_f64, 0.3_f64), ("last-node-reverse", 0.3, -0.1)] {
        let mut value = [0.];
        let (mut minimum, mut maximum) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut seen_end = false;
        OdeIntegrator::default().integrate(&mut value, start, end, OdeOptions {
            accuracy: 1e-9, initial_step: 1., minimum_step: 0., scale: None,
            quadrature: true, rounding: None, rate: None,
        }, |t, _, dy| {
            minimum = minimum.min(t);
            maximum = maximum.max(t);
            seen_end |= t == end;
            dy[0] = 1.;
            Ok(())
        })?;
        println!("{name}\t{:.17e}\t{minimum:.17e}\t{maximum:.17e}\t{}", value[0], u8::from(seen_end));
    }
    Ok(())
}
