// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the bounded reconstruction cases in intersect/views.rs.

use solidcore::{
    Kernel, SolidError,
    geom::{tol::{USE_DEFAULT, approx_tol3d}, vector3d::Vec3},
    intersect::views::{curves_from_views, views_do_not_meet},
    nurbs::{crv_basic::Curve, math::{CPoint, NOW}},
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let k = Kernel::default();
    let side = bezier(&[
        [0., 0., 0.], [3., 0., 2.], [6., 0., -1.], [9., 0., 1.],
    ])?;
    let plan = |shift: f64| bezier(&[
        [shift - 3., 1., 0.], [shift + 2., 4., 0.], [shift + 7., 2., 0.], [shift + 12., 5., 0.],
    ]);
    let wide = bezier(&[
        [-92.06693847750134, 0., -39.76423812596792],
        [0., 0., 18.451591211372346],
        [73.55298836314594, 0., 15.024361734430357],
    ])?;
    let broad = bezier(&[
        [-16.758544054811637, -82.27159357644084, 0.],
        [42.459806193714414, -83.42331426400659, 0.],
        [76.37870944288886, -34.86770213654586, 0.],
    ])?;
    let oblique_a = bezier(&[[0., 50., 50.], [10., 52., 52.]])?;
    let oblique_b = bezier(&[[2., 6., 42.], [8., 10., 60.]])?;
    let plan = plan(0.)?;
    let shifted = bezier(&[[20., 1., 0.], [25., 4., 0.], [30., 2., 0.], [35., 5., 0.]])?;
    println!("tolerance\t{:.17e}", approx_tol3d(&k, USE_DEFAULT));
    for (name, a, da, b, db) in [
        ("cubic", &side, Vec3::Y, &plan, Vec3::new(0., 0., 3.)),
        ("model-scale", &wide, Vec3::Y, &broad, Vec3::Z),
        ("oblique", &oblique_a, Vec3::new(0., 1., 1.), &oblique_b, -Vec3::Z),
        ("disjoint", &side, Vec3::Y, &shifted, Vec3::Z),
        ("parallel", &side, Vec3::Y, &plan, Vec3::Y),
        ("antiparallel", &side, Vec3::Y, &plan, Vec3::new(0., -2., 0.)),
        ("zero", &side, Vec3::ZERO, &plan, Vec3::Z),
        ("nonfinite", &side, Vec3::Y, &plan, Vec3::new(f64::NAN, 0., 1.)),
    ] {
        match curves_from_views(&k, a, da, b, db) {
            Ok(curves) => {
                print!("{name}\t{}", curves.len());
                for curve in curves {
                    let domain = curve.natural_interval();
                    for i in 0..=8 {
                        let t = domain.min() + (domain.max() - domain.min()) * f64::from(i) / 8.;
                        let p = curve.evaluate_point(&k, t)?;
                        print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
                    }
                }
                println!();
            }
            Err(e) if views_do_not_meet(&e) => println!("{name}\t0"),
            Err(SolidError::InvalidInput { .. }) => println!("{name}\t-1"),
            Err(e) => return Err(e.into()),
        }
    }
    Ok(())
}

fn bezier(points: &[[f64; 3]]) -> Result<Curve, SolidError> {
    let controls = points.iter().map(|p| CPoint::new(p[0], p[1], p[2], NOW)).collect();
    let knots = vec![0.; points.len()].into_iter().chain(vec![1.; points.len()]).collect();
    Ok(Curve::new(controls, points.len() - 1, knots)?)
}
