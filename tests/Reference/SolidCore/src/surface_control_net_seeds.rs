// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays objective_and_guesses, control_net_helpers and seams_from_control_points in surface_point_solve/p1.rs.

use solidcore::{
    Kernel,
    geom::{extent2d::Extent2d, global_solver::{SolutionRequested, SolverOperation}},
    math::{Point2, Point3},
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic::Surface as Nurbs},
    surface::{surface::{Surface, p2::{SurfaceEval, SurfaceKind}}, surface_point_solve::p1::SurfPtGlobalSolver},
    topology::ObjectHandle,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let k = Kernel::default();
    let full = Extent2d::from_bounds(0., 0., 1., 1.);
    let trim = Extent2d::from_bounds(0.3, 0.2, 0.7, 0.6);
    let affine = single_span(1, 1, |i, j| [i as f64, j as f64, 0., 1.])?;
    let skew = single_span(1, 1, |i, j| [i as f64 + 0.9 * j as f64, 0.1 * j as f64, 0., 1.])?;
    let collapsed = single_span(1, 1, |i, _| [2. * i as f64, 0., 0., 1.])?;
    let folded = single_span(2, 2, |i, j| {
        let x = if i == 2 && j == 1 { 0. } else { i as f64 };
        [x, j as f64, 0., 1.]
    })?;
    let coincident = single_span(2, 2, |i, j| {
        let x = if i == 1 && j == 1 { 0. } else { i as f64 };
        [x, j as f64, 0., 1.]
    })?;
    let rational = single_span(2, 1, |i, j| {
        [[1., -1., 1.][i], j as f64, 0., [1., 0.6, 1.][i]]
    })?;
    let target = Point3::new(0.25, 0.75, 2.);
    for (name, surface, bounds, target, leg) in [
        ("affine", &affine, &full, target, [0, 0]),
        ("clipped", &affine, &trim, target, [0, 0]),
        ("skew", &skew, &full, Point3::new(1.15, -0.1, 0.4), [1, 0]),
        ("collapsed", &collapsed, &full, Point3::new(0.5, 0.3, 0.4), [0, 0]),
        ("folded", &folded, &full, Point3::new(0.25, 0.25, 1.), [1, 1]),
        ("coincident", &coincident, &full, Point3::new(0.3, 1.25, 1.), [1, 1]),
        ("rational", &rational, &full, Point3::new(0.625, 0.4, 0.3), [1, 0]),
    ] {
        let solver = SurfPtGlobalSolver::new(&k, surface, bounds, SolverOperation::Minimize,
            target, 1e-8, None, SolutionRequested::All)?;
        let guess = solver.find_polygon_triangle_guess((0, 0))?;
        let foot = solver.refine_guess_polygon_leg(leg[0], leg[1])?;
        row(name, &[guess.uv.x, guess.uv.y, guess.best_idx_u as f64, guess.best_idx_v as f64,
            guess.best_dist, guess.ave_cpt_dist, f64::from(guess.suspicious), foot.x, foot.y]);
    }

    let ring = single_span(3, 1, |i, j| {
        let (x, y) = [(1., 0.), (0., 1.), (-1., 0.), (1., 0.)][i];
        [x, y, j as f64, 1.]
    })?;
    let SurfaceKind::BSpline(spline) = ring.kind() else { panic!("expected spline") };
    let (nu, nv, controls) = spline.control_points()?;
    for (key, target, iu, iv) in [
        ("seam-high", Point3::new(0., -0.6, 0.), 0, 0),
        ("seam-low", Point3::new(0.6, 0.6, 0.), 3, 1),
        ("seam-interior", Point3::new(0.6, 0.6, 0.), 1, 1),
    ] {
        let solver = SurfPtGlobalSolver::new(&k, &ring, &full, SolverOperation::Minimize,
            target, 1e-8, None, SolutionRequested::All)?;
        let (u, v) = solver.check_guess_for_seams_cpts(iu, iv, nu, nv, &controls, false)?;
        row(key, &[u as f64, v as f64]);
    }

    let on_folded_support = Point3::new(0.625, 0.4, 0.);
    let clipped = Extent2d::from_bounds(0.5, 0., 1., 1.);
    for (key, domain) in [("global", &full), ("global-clipped", &clipped)] {
        let solutions = rational.global_point_solve_1::<ObjectHandle>(
            &k, domain, SolverOperation::Intersect, on_folded_support, 1e-8, None, SolutionRequested::All, None)?;
        let mut locations = solutions.as_slice().iter().map(|solution| {
            Ok((solution.start.param(0)?, solution.start.param(1)?))
        }).collect::<solidcore::Result<Vec<(f64, f64)>>>()?;
        locations.sort_by(|a,b| a.0.total_cmp(&b.0));
        let mut values = vec![locations.len() as f64];
        for (u, v) in locations {
            let point = rational.evaluate_point(&k, solidcore::math::Point2::new(u, v))?;
            values.extend([u, v, point.x, point.y, point.z, point.distance(on_folded_support)]);
        }
        row(key, &values);
    }
    extrema_and_strides(&k, &affine, &collapsed, &ring, &full, &trim)?;
    Ok(())
}

fn extrema_and_strides(
    k: &Kernel, affine: &Surface, collapsed: &Surface, ring: &Surface,
    full: &Extent2d, trim: &Extent2d,
) -> Result<(), Box<dyn std::error::Error>> {
    use SolverOperation::{Maximize, Minimize, Normalize, Signed3dDirectedMaximize};
    let parabola = single_span(2, 1, |i, j| [f64::from(i == 2), j as f64, 0., 1.])?;
    let square = [1., -1., 1.];
    let bowl = single_span(2, 2, |i, j| [i as f64 - 1., j as f64 - 1., square[i] + square[j], 1.])?;
    let crest = single_span(2, 2, |i, j| {
        let (x, y) = (i as f64 - 1., j as f64 - 1.);
        [x, y, 2. - square[i] - square[j] + 0.4 * x - 0.6 * y - 0.13, 1.]
    })?;
    let far_target = Point3::new(0., 0., 3.);
    let far = SurfPtGlobalSolver::new(k, &bowl, full, Maximize, far_target,
        1e-8, None, SolutionRequested::Single)?;
    let leg = far.refine_guess_polygon_leg(1, 1)?;
    row("maximum-leg", &[leg.x, leg.y]);
    let center = bowl.evaluate_point(k, Point2::new(0.5, 0.5))?;
    row("maximum-bowl-center", &[center.x, center.y, center.z, center.distance(far_target)]);
    let plane_target = Point3::new(1.5, 1.4, 2.);
    let corner = affine.evaluate_point(k, Point2::new(0., 0.))?;
    row("maximum-plane-corner", &[corner.x, corner.y, corner.z, corner.distance(plane_target)]);
    let clipped = Extent2d::from_bounds(0.1, 0.1, 0.55, 0.85);
    for (key, surface, domain, input, op) in [
        ("maximum-global", &bowl, full, far_target, Maximize),
        ("maximum-plane", affine, full, plane_target, Maximize),
        ("directed-global", &crest, full, Point3::new(0.25, -0.4, 1.), Signed3dDirectedMaximize),
        ("directed-clipped", &crest, &clipped, Point3::new(0.25, -0.4, 1.), Signed3dDirectedMaximize),
        ("directed-reverse", &crest, full, Point3::new(-0.25, 0.4, -1.), Signed3dDirectedMaximize),
    ] {
        let solver = SurfPtGlobalSolver::new(k, surface, domain, op, input, 1e-8, None, SolutionRequested::Single)?;
        let solved = surface.global_point_solve_1::<ObjectHandle>(k, domain, op, input,
            1e-8, None, SolutionRequested::Single, None)?;
        let mut values = vec![solved.len() as f64];
        if let Some(solution) = solved.get(0) {
            let uv = Point2::new(solution.start.param(0)?, solution.start.param(1)?);
            let point = surface.evaluate_point(k, uv)?;
            let scalar = if op == Maximize { point.distance(input) } else { point.dot(input) / input.length() };
            values.extend([uv.x, uv.y, point.x, point.y, point.z, scalar]);
        }
        if op == Signed3dDirectedMaximize {
            let seed = solver.find_polygon_triangle_guess((0, 0))?;
            values.extend([seed.uv.x, seed.uv.y]);
        }
        row(key, &values);
    }

    let seam = SurfPtGlobalSolver::new(k, ring, full, Signed3dDirectedMaximize,
        Point3::new(0., -1., 0.), 1e-8, None, SolutionRequested::Single)?;
    let seed = seam.find_polygon_triangle_guess((0, 0))?;
    row("directed-seam", &[seed.uv.x, seed.uv.y]);

    for (key, surface, domain, target, uv, op) in [
        ("stride-plane", affine, full, Point3::new(0.8, 0.3, 1.), Point2::new(0.1, 0.9), Minimize),
        ("stride-clipped", affine, trim, Point3::new(2., -0.1, 1.), Point2::new(0.35, 0.4), Minimize),
        ("stride-singular", collapsed, full, Point3::new(0.25, 0.75, 1.), Point2::new(0.4, 0.3), Minimize),
        ("stride-short", &parabola, full, Point3::new(0.35, 0.41, 1.), Point2::new(0.55, 0.4), Minimize),
        ("stride-long", &parabola, full, Point3::new(0.36, 0.5, 1.), Point2::new(0.25, 0.5), Minimize),
        ("stride-maximum", &parabola, full, Point3::new(0.36, 0.5, 1.), Point2::new(0.25, 0.5), Maximize),
        ("stride-normal", &parabola, full, Point3::new(0.36, 0.5, 1.), Point2::new(0.25, 0.5), Normalize),
    ] {
        let solver = SurfPtGlobalSolver::new(k, surface, domain, op, target, 1e-8, None, SolutionRequested::All)?;
        let mut evaluation = SurfaceEval::new(k, Some(surface));
        evaluation.set_uv(uv);
        if let Some((next, score)) = solver.check_bad_guess_stride(k, &mut evaluation)? {
            row(key, &[1., next.uv().x, next.uv().y, score]);
        } else {
            row(key, &[0.]);
        }
    }
    Ok(())
}

fn single_span(du: usize, dv: usize, point: impl Fn(usize, usize) -> [f64; 4]) -> solidcore::Result<Surface> {
    let knots = |degree| [vec![0.; degree + 1], vec![1.; degree + 1]].concat();
    let controls = (0..=du).map(|i| (0..=dv).map(|j| {
        let [x, y, z, w] = point(i, j);
        CPoint::new(x * w, y * w, z * w, w)
    }).collect()).collect();
    let mut nurbs = Nurbs::new(controls, du, dv, knots(du), knots(dv))?;
    nurbs.prune_rat();
    Ok(Surface::from(BSplineSurface::from_nurb(nurbs, false)))
}

fn row(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
