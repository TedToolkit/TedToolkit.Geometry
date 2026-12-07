// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays curve/line.rs clipped projection and the segments_apart regression.

use solidcore::{
    Vec3,
    curve::line::{BoundedLineOptions, CurveLocationType, Line},
    geom::{extent1d::Extent1d, global_solver::SolverOperation},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let line = Line::infinite(Vec3::new(10., -2., 3.), Vec3::new(4., 0., 0.), 3, false);
    let range = Extent1d::from_min_max(1., 3.);
    for (name, point) in [
        ("project-interior", Vec3::new(18., 1., 7.)),
        ("project-before", Vec3::new(10., 1., 7.)),
        ("project-after", Vec3::new(26., 1., 7.)),
        ("project-on-line", Vec3::new(18., -2., 3.)),
    ] {
        let solutions = line.drop_point_fast::<u8>(&range, SolverOperation::Minimize, point, 0., None, None)?;
        let solution = &solutions[0].start;
        let parameter = solution.parameters[0];
        let closest = line.evaluate_point(parameter);
        println!("{name}\t{parameter:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            closest.x, closest.y, closest.z, solution.solution_value);
    }
    let bounded = Line::bounded(Vec3::new(10., -2., 3.), Vec3::new(1., 0., 0.), &range,
        &BoundedLineOptions { scale: 4., ..BoundedLineOptions::default() });
    for (name, point) in [
        ("invert-interior", Vec3::new(18., -2., 3.)),
        ("invert-endpoint", Vec3::new(22., -2., 3.)),
        ("invert-scaled-close", Vec3::new(18., -2. + 1e-11, 3.)),
        ("invert-away", Vec3::new(18., -2. + 1e-8, 3.)),
        ("invert-outside", Vec3::new(26., -2., 3.)),
    ] {
        let (t, location) = bounded.step_inversion(point);
        println!("{name}\t{t:.17e}\t{}", u8::from(matches!(location, CurveLocationType::Interior)));
    }
    for (name, operation, point, tolerance) in [
        ("step-farthest", SolverOperation::Maximize, Vec3::new(10., -2., 3.), 0.),
        ("step-farthest-tie", SolverOperation::Maximize, Vec3::new(18., 1., 7.), 0.),
        ("step-normal-outside", SolverOperation::Normalize, Vec3::new(26., -2., 3.), 0.),
        ("step-intersect-close", SolverOperation::Intersect, Vec3::new(18., -2., 3. + 0.125), 0.125),
        ("step-intersect-away", SolverOperation::Intersect, Vec3::new(18., -2., 3. + 0.25), 0.125),
    ] {
        let solutions = bounded.global_point_solve_step::<u8>(&range, operation, point, tolerance, None);
        print!("{name}\t{}", solutions.len());
        for solution in solutions {
            print!("\t{:.17e}\t{:.17e}", solution.start.parameters[0], solution.start.solution_value);
        }
        println!();
    }

    let first = Line::from_points(Vec3::ZERO, Vec3::new(4., 0., 0.), 3);
    let unit = Extent1d::from_min_max(0., 1.);
    let tol = 0.125;
    for (name, start, end) in [
        ("cross", Vec3::new(1., -1., 0.), Vec3::new(1., 1., 0.)),
        ("touch", Vec3::new(4., 0., 0.), Vec3::new(4., 1., 0.)),
        ("overlap", Vec3::new(2., 0., 0.), Vec3::new(5., 0., 0.)),
        ("within", Vec3::new(1., 0.0625, 0.), Vec3::new(3., 0.0625, 0.)),
        ("at-tolerance", Vec3::new(1., 0.125, 0.), Vec3::new(3., 0.125, 0.)),
        ("apart", Vec3::new(1., 0.25, 0.), Vec3::new(3., 0.25, 0.)),
        ("skew-apart", Vec3::new(2., -1., -0.25), Vec3::new(2., 1., -0.25)),
    ] {
        let second = Line::from_points(start, end, 3);
        let apart = first.segments_apart(&unit, &second, &unit, tol);
        let reversed = second.segments_apart(&unit, &first, &unit, tol);
        let solutions = first.intersect_with_line::<u8>(&unit, &second, &unit, tol, None, None)?;
        assert!(!apart || solutions.solutions.is_empty());
        println!("{name}\t{}\t{}\t{}", u8::from(apart), u8::from(reversed), solutions.solutions.len());
    }
    Ok(())
}
