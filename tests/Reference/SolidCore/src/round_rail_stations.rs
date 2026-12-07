// Replays the point projection and endpoint corrections used by blend/fillet_geom/p3.rs.

use std::error::Error;

use solidcore::{
    Kernel, Point3, Vec3,
    curve::curve::{Curve, p1::GlobalPointSolveOptions},
    geom::{geom_utility::p1::line_closest_point, global_solver::{SolutionRequested, SolverOperation}},
    math::EFF_ZERO,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as Nurb, math::{CPoint, NOW}},
    surface::surface::p4::NoObject,
};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let guide = spline(&[(0., 0.), (1., 0.), (1., 1.), (0., 1.), (0., 0.)],
        vec![0., 0., 1., 2., 3., 4., 4.])?;
    let first = spline(&[(0., 2.), (4., 2.)], vec![0., 0., 4., 4.])?;
    let second = spline(&[(0., -2.), (8., -2.)], vec![0., 0., 4., 4.])?;
    let open = spline(&[(5., 2.), (13., 2.)], vec![2., 2., 6., 6.])?;

    for (name, x) in [("split-off", 0.5), ("no-wrap", 6.)] {
        emit(&kernel, name, [uv(&first, 2.), (&second, Vec3::new(x, -2.2, 0.), false), uv(&first, 1.)])?;
    }
    emit(&kernel, "merged-end", [uv(&first, 0.9999995), uv(&first, 1.), uv(&first, 0.99999975), uv(&first, 2.)])?;
    emit(&kernel, "authored-seam", [uv(&first, 3.5), (&second, Vec3::new(0., -2.5, 0.), false)])?;
    emit(&kernel, "spatial-seam", [(&guide, Vec3::new(-0.1, 0.5, 0.), false), (&guide, Vec3::ZERO, true)])?;
    emit(&kernel, "open-extension", [uv(&open, 15.), uv(&open, 3.), uv(&open, 8.)])?;
    Ok(())
}

fn spline(points: &[(f64, f64)], knots: Vec<f64>) -> Result<Curve, Box<dyn Error>> {
    let controls = points.iter().map(|&(x, y)| CPoint::new(x, y, 0., NOW)).collect();
    Ok(Curve::from(BSplineCurve::from_nurb(Nurb::new(controls, 1, knots)?, 3, false)))
}

fn uv(curve: &Curve, x: f64) -> (&Curve, Point3, bool) {
    (curve, Vec3::new(x, 2.25, 0.), false)
}

fn emit<const N: usize>(kernel: &Kernel, name: &str, ends: [(&Curve, Point3, bool); N]) -> Result<(), Box<dyn Error>> {
    print!("{name}");
    for (curve, point, spatial_terminal) in ends {
        let interval = curve.natural_interval();
        let solutions = curve.global_point_solve::<NoObject>(kernel, &interval, SolverOperation::Minimize,
            point, EFF_ZERO, SolutionRequested::Single, &GlobalPointSolveOptions::default())?;
        let mut parameter = solutions.get(0).ok_or("missing rail-end projection")?.start.param(0)?;
        if interval.is_value_on_boundary(parameter, EFF_ZERO).0 {
            let jet = curve.evaluate(kernel, parameter, 1, true, true)?;
            parameter += line_closest_point(jet[0], jet[1], point);
        }
        if spatial_terminal && interval.is_value_on_boundary(parameter, EFF_ZERO).0 {
            parameter = interval.max();
        }
        print!("\t{parameter:.17e}");
    }
    println!();
    Ok(())
}
