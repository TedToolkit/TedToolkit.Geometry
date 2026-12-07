use solidcore_step::{
    geom::{Curve, Surface, Trim, TrimPreference},
    p21,
    read::{Reader, Units},
    units,
};
use std::{error::Error, f64::consts::PI};
use super::step_exchange::{written_curve, written_surface};

#[path = "step_spline_records.rs"]
mod spline_records;

const FIXTURE: &str = include_str!("../../Step/step_splines.stp");
const CLOSED_CYLINDER: &str =
    include_str!("../../../../.reference/solidcore-legacy/crates/solidcore-step/tests/fixtures/closed-spline-cylinder.step");

pub fn run() -> Result<(), Box<dyn Error>> {
    spline_records::run()?;
    let exchange = p21::parse(FIXTURE)?;
    let mut reader = Reader::new(&exchange, Units::default());
    for (id, ts) in [
        (20, [0., 0.25, 0.5, 1.]),
        (21, [0., 0.3, 0.7, 1.]),
        (22, [0., 0.5, 1.5, 2.]),
        (23, [0., 0.25, 0.5, 1.]),
        (24, [0., 0.25, 0.75, 1.]),
        (25, [0., 0.5, 1.5, 2.]),
        (26, [0., 0.5, 1.5, 2.]),
    ] {
        let curve = reader.curve(id)?;
        observe_curve(&format!("curve-{id}"), &curve, ts)?;
        let written = written_curve(&curve)?;
        observe_curve(&format!("written-curve-{id}"), &written, ts)?;
        if let Curve::BSpline(spline) = &*curve {
            let (lo, hi) = spline.domain().ok_or("spline domain")?;
            let mut data = vec![spline.degree as f64, lo, hi, spline.points.len() as f64];
            data.extend(expand(&spline.knots, &spline.multiplicities));
            if let Some(weights) = &spline.weights {
                data.extend(weights);
            }
            emit(&format!("curve-data-{id}"), &data);
        }
    }

    for id in 40..=45 {
        let surface = reader.surface(id)?;
        let Surface::BSpline(spline) = &*surface else { return Err("expected spline".into()) };
        let u_knots = expand(&spline.u_knots, &spline.u_multiplicities);
        let v_knots = expand(&spline.v_knots, &spline.v_multiplicities);
        let mut data = vec![spline.u_degree as f64, spline.v_degree as f64, u_knots.len() as f64, v_knots.len() as f64];
        data.extend(u_knots);
        data.extend(v_knots);
        if let Some(weights) = &spline.weights {
            data.extend(weights.iter().flatten());
        }
        emit(&format!("surface-data-{id}"), &data);
        let u1 = if id == 45 { 1.25 } else { 1.0 };
        let samples = [[0., 0.], [0.25, 0.75], [0.5, 0.5], [u1, 0.5]];
        observe_surface(&format!("surface-{id}"), &surface, samples)?;
        let written = written_surface(&surface)?;
        observe_surface(&format!("written-surface-{id}"), &written, samples)?;
    }

    let context = units::context(&exchange, 103);
    let mut inch = Reader::new(&exchange, context.units);
    for (id, parameters) in [
        (30, [0., PI / 4., PI / 2.]),
        (31, [PI / 12., 0., -PI / 12.]),
        (32, [PI / 2., 3. * PI / 4., PI]),
        (33, [0., PI / 4., PI / 2.]),
        (34, [PI / 3., PI / 4., PI / 6.]),
        (35, [1.5, 1.75, 2.]),
        (36, [0.75, 0.5, 0.25]),
        (37, [0.25, 0.5, 0.75]),
        (38, [0., PI, 2. * PI]),
        (39, [0.5, 0.75, 1.]),
    ] {
        let curve = inch.curve(id)?;
        let written = written_curve(&curve)?;
        for (prefix, source) in [("", &curve), ("written-", &written)] {
            let Curve::Trimmed { trim_1, trim_2, sense, preference, .. } = &**source else {
                return Err("expected trimmed curve".into());
            };
            let preference = match preference {
                TrimPreference::Unspecified => 0.,
                TrimPreference::Cartesian => 1.,
                TrimPreference::Parameter => 2.,
            };
            let mut data = vec![f64::from(*sense), preference, trim_1.len() as f64, trim_2.len() as f64];
            for trim in trim_1.iter().chain(trim_2) {
                match trim {
                    Trim::Point(p) => {
                        data.push(0.);
                        data.extend(p);
                    }
                    Trim::Parameter(t) => data.extend([1., *t]),
                }
            }
            emit(&format!("{prefix}trim-data-{id}"), &data);
            // The low-level Rust evaluator reads basis parameters; the managed view orients the interval.
            observe_curve(&format!("{prefix}trim-{id}"), source, parameters)?;
        }
    }
    for id in 50..=52 {
        let surface = inch.surface(id)?;
        let written = written_surface(&surface)?;
        for (prefix, source) in [("", &surface), ("written-", &written)] {
            let Surface::RectangularTrimmed { u1, u2, v1, v2, u_sense, v_sense, .. } = &**source else {
                return Err("expected rectangular surface".into());
            };
            emit(&format!("{prefix}rectangle-data-{id}"), &[*u1, *v1, *u2, *v2, f64::from(*u_sense), f64::from(*v_sense)]);
            observe_surface(&format!("{prefix}rectangle-{id}"), source, [[*u1, *v1], [*u2, *v2]])?;
        }
    }
    let errors = [60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 75]
        .map(|id| f64::from(if matches!(id, 66 | 68 | 71) { reader.surface(id).is_err() } else { reader.curve(id).is_err() }));
    emit("errors", &errors);

    let cylinder = p21::parse(CLOSED_CYLINDER)?;
    let mut reader = Reader::new(&cylinder, units::context(&cylinder, 5).units);
    let rim = reader.curve(23)?;
    observe_curve("closed-rim", &rim, [0., 0.5, 1.5, 2.5, 3.5, 4.])?;
    Ok(())
}

fn expand(knots: &[f64], multiplicities: &[usize]) -> Vec<f64> {
    knots.iter().zip(multiplicities).flat_map(|(value, count)| std::iter::repeat_n(*value, *count)).collect()
}

fn observe_curve<const N: usize>(key: &str, curve: &Curve, samples: [f64; N]) -> Result<(), Box<dyn Error>> {
    let mut values = Vec::new();
    for t in samples {
        values.push(t);
        values.extend(curve.point(t).ok_or("curve sample")?);
    }
    emit(key, &values);
    Ok(())
}

fn observe_surface<const N: usize>(key: &str, surface: &Surface, samples: [[f64; 2]; N]) -> Result<(), Box<dyn Error>> {
    let mut values = Vec::new();
    for [u, v] in samples {
        values.extend([u, v]);
        values.extend(surface.point(u, v).ok_or("surface sample")?);
    }
    emit(key, &values);
    Ok(())
}

fn emit(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
