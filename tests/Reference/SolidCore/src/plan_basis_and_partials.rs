use std::error::Error;

use solidcore::Vec3;
use solidcore::eval::plan::{EvalCurve, EvalSurface};
use solidcore::eval::plan::basis::{Side, basis_derivatives, local_basis};
use solidcore::eval::plan::partials::orders;

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    for (key, knots, t, side) in [
        ("degree-zero-left", &[0., 1.][..], 1., Side::Left),
        ("degree-zero-right", &[0., 1.][..], 1., Side::Right),
        ("repeat-left", &[0., 0.25, 0.25, 1., 1.][..], 0.25, Side::Left),
        ("repeat-right", &[0., 0.25, 0.25, 1., 1.][..], 0.25, Side::Right),
        ("outside", &[-2., -1., -0.2, 1., 4.][..], 4.01, Side::Right),
        ("collapsed", &[4., 4., 4., 4.][..], 4., Side::Right),
        ("interior", &[-2., -1., -0.2, 1., 4.][..], 0.3, Side::Right),
    ] {
        print_row(&format!("plan-basis-{key}"), local_basis(knots, t, side, 5));
    }
    let knots = [-1., -1., -1., -0.25, 0.6, 0.6, 1.5, 1.5, 1.5];
    for (key, t) in [("active", 0.6), ("active-end", 1.5)] {
        let (first, basis) = basis_derivatives(&knots, 2, 6, t, 4).ok_or("missing basis derivatives")?;
        let mut row = vec![first as f64];
        for k in 0..=4 {
            row.extend(basis.iter().map(|b| b[k]));
        }
        print_row(&format!("plan-basis-{key}"), row);
    }

    let plane = EvalSurface::Plane {
        origin: Vec3::new(1., 2., 3.), du: Vec3::new(2., 1., -1.), dv: Vec3::new(-1., 3., 2.),
    };
    emit("plane", &plane, -0.7, 1.1)?;

    let ku = vec![0., 0., 0., 0., 1., 1., 1., 1.];
    let kv = vec![0., 0., 0., 1., 1., 1.];
    let controls = (0..3).flat_map(|j| (0..4).map(move |i| {
        let (a, b) = (f64::from(i), f64::from(j));
        let w = 1. + 0.2 * a + 0.13 * b * b + 0.07 * a * b;
        [w * (a + 0.2 * b), w * (b - 0.1 * a), w * (0.3*a*a + 0.12*b*b*b - 0.22*a*b), w]
    })).collect::<Vec<_>>();
    let rational = EvalSurface::nurbs([3, 2], [ku.clone(), kv.clone()], [4, 3], controls.clone());
    let periodic = EvalSurface::Nurbs {
        degree: [3, 2], knots: [ku, kv], count: [4, 3], ctrl: controls, closed: [true, false],
    };
    emit("rational", &rational, 0.37, 0.61)?;
    emit("periodic", &periodic, 1.37, 0.61)?;
    emit_line("line", &rational, [0.37, 0.61], [0.8, -0.45])?;

    let profile = EvalCurve {
        degree: 2, knots: vec![-2., -2., -2., 3., 3., 3.],
        ctrl: vec![[2., 0., 1., 1.], [0.9*0.68, 0.2*0.68, 1.5*0.68, 0.68], [3., 1., 4., 1.]],
    };
    let curve = profile.derivatives(0.7, 4).ok_or("missing rational curve derivatives")?;
    print_row("plan-partials-curve", curve.into_iter().flat_map(|p| [p.x, p.y, p.z]));
    let transform = [[-2., 0.2, 0., 1.], [0., 1.5, -0.3, 2.], [0.1, 0., 2., 3.]];
    for (key, swap, u, v) in [("revolved", false, 0.7, 0.61), ("swapped", true, 0.61, 0.7)] {
        let surface = EvalSurface::Revolved {
            profile: profile.clone(), origin: Vec3::new(0.5, -0.25, 0.8), axis: Vec3::Z, transform, swap,
        };
        emit(key, &surface, u, v)?;
    }

    let piecewise = EvalSurface::nurbs([1, 1], [vec![-1., -1., 0., 1., 1.], vec![0., 0., 1., 1.]], [3, 2],
        [0., 1.].into_iter().flat_map(|y| [-1., 0., 2.].map(|x| [x, y, 0., 1.])).collect());
    emit_line("line-left", &piecewise, [-1., 0.], [1., -1.])?;
    emit_line("line-right", &piecewise, [1., 0.], [1., -1.])?;
    let pole = EvalSurface::nurbs([1, 1], [vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]], [2, 2],
        vec![[1., 0., 0., 1.], [1., 0., 0., -1.], [1., 1., 0., 1.], [1., -1., 0., -1.]]);
    print_row("plan-partials-line-refusals", [
        piecewise.spline_line_derivatives([0., 0.], [1., -1.]).is_none(),
        piecewise.spline_line_derivatives([-1.01, 0.], [1., -1.]).is_none(),
        periodic.spline_line_derivatives([0.37, 0.61], [0.8, -0.45]).is_none(),
        pole.spline_line_derivatives([0.5, 0.5], [1., 0.]).is_none(),
    ].map(|flag| f64::from(u8::from(flag))));
    Ok(())
}

fn emit(key: &str, source: &EvalSurface, u: f64, v: f64) -> Result<(), Box<dyn Error>> {
    let partials = source.partials(u, v).ok_or("missing surface partials")?;
    print_row(&format!("plan-partials-{key}"), orders().flat_map(|(i, j)| {
        let p = partials[i][j];
        [p.x, p.y, p.z]
    }));
    Ok(())
}

fn emit_line(key: &str, source: &EvalSurface, uv: [f64; 2], direction: [f64; 2]) -> Result<(), Box<dyn Error>> {
    let line = source.spline_line_derivatives(uv, direction).ok_or("missing parameter line derivatives")?;
    print_row(&format!("plan-partials-{key}"), line.into_iter().flat_map(|p| [p.x, p.y, p.z]));
    Ok(())
}
