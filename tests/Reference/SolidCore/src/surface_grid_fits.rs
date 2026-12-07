use std::error::Error;

use solidcore::Vec3;
use solidcore::nurbs::crv_fit::p1::{DataDir, ParamMethod, interp_knot_vector};
use solidcore::nurbs::knots::{KnotVector, Side};
use solidcore::nurbs::math::CPoint;
use solidcore::nurbs::srf_basic::Surface;
use solidcore::nurbs::srf_fit::{func_interp, interp_given_knots, interp_params, lst_sq_approx, param_values};
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::primitive::api_surface_ops::{create_surface, create_surface_from_corner_points, create_surface_from_ordered_points};

use super::portable_sweep_faces::print_row;

const U: [f64; 5] = [-2., -1.1, 0.5, 1.55, 3.];
const V: [f64; 4] = [-1., -0.18, 0.89, 2.];
const KU: [f64; 9] = [-2., -2., -2., -2., 0.72, 3., 3., 3., 3.];
const KV: [f64; 7] = [-1., -1., -1., 0.42, 2., 2., 2.];

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let points = grid(5, 4);
    for (key, mode) in [("surface-fit-uniform-sites", ParamMethod::Uniform),
        ("surface-fit-chord-sites", ParamMethod::ChordLength), ("surface-fit-centripetal-sites", ParamMethod::Centripetal)] {
        let (u, v) = param_values(&points, mode)?;
        print_row(key, u.into_iter().chain(v));
    }
    let collapsed = vec![vec![Vec3::new(1., 1., 1.); 3]; 4];
    print_row("surface-fit-collapsed-axis", interp_params(&collapsed, ParamMethod::Centripetal, DataDir::U)?);
    let single = vec![vec![Vec3::ZERO, Vec3::X, Vec3::new(3., 0., 0.)]];
    print_row("surface-fit-single-axis", interp_params(&single, ParamMethod::ChordLength, DataDir::U)?);
    let (ku, kv) = (KnotVector::from_slice(&KU)?, KnotVector::from_slice(&KV)?);
    let surface = interp_given_knots(&points, &U, &V, &ku, &kv, 3, 2)?;
    emit("surface-fit-explicit-net", &surface, false);

    let homogeneous: Vec<Vec<CPoint>> = points.iter().enumerate().map(|(i, row)| row.iter().enumerate()
        .map(|(j, p)| CPoint::new(p.x, p.y, p.z, if i == 2 && j == 1 { 0. } else { 1. - 0.65*(i as f64) + 0.3*(j as f64) }))
        .collect()).collect();
    let surface = interp_given_knots(&homogeneous, &U, &V, &ku, &kv, 3, 2)?;
    emit("surface-fit-homogeneous-net", &surface, true);
    for (key, mode) in [("surface-fit-homogeneous-chord-sites", ParamMethod::ChordLength),
        ("surface-fit-homogeneous-centripetal-sites", ParamMethod::Centripetal)] {
        let (u, v) = param_values(&homogeneous, mode)?;
        print_row(key, u.iter().chain(&v).copied());
        if mode == ParamMethod::ChordLength {
            let (ku, kv) = (interp_knot_vector(&u, 3)?, interp_knot_vector(&v, 2)?);
            let surface = interp_given_knots(&homogeneous, &u, &v, &KnotVector::from_slice(&ku)?,
                &KnotVector::from_slice(&kv)?, 3, 2)?;
            emit("surface-fit-homogeneous-automatic", &surface, true);
        }
    }
    let weights = [-2., 0., 4.].map(|w| vec![CPoint::new(0., 0., 0., w), CPoint::new(0., 0., 0., w + 0.5)]).to_vec();
    print_row("surface-fit-weight-only-axis", interp_params(&weights, ParamMethod::ChordLength, DataDir::U)?);

    let ordered: Vec<Vec3> = grid(5, 7).into_iter().flatten().collect();
    let fixed = create_surface_from_ordered_points(&ordered, 5, 7)?;
    emit("surface-fit-ordered-bicubic", fixed.gw_nurb().ok_or("ordered fit has no NURBS")?, false);
    let custom = BSplineSurface::approximate_points(&ordered, 5, 7, 2, 4)?;
    emit("surface-fit-ordered-custom", custom.gw_nurb().ok_or("custom fit has no NURBS")?, false);
    let control = create_surface(&ordered, 5, 7)?;
    emit("surface-fit-bicubic-controls", control.gw_nurb().ok_or("bicubic surface has no NURBS")?, false);
    let corner = create_surface_from_corner_points(Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::new(1., 1., 2.))?;
    emit("surface-fit-bilinear-controls", corner.gw_nurb().ok_or("bilinear surface has no NURBS")?, false);
    print_row("surface-fit-ordered-refusals", [
        create_surface_from_ordered_points(&ordered[..34], 5, 7).is_err(),
        create_surface_from_ordered_points(&ordered[..21], 3, 7).is_err(),
        BSplineSurface::approximate_points(&[], 0, 4, 3, 3).is_err(),
        create_surface(&ordered[..34], 5, 7).is_err(),
    ].map(|flag| f64::from(u8::from(flag))));

    let values = (0..5).map(|i| (0..4).map(|j| {
        let (x, y) = (f64::from(i), f64::from(j));
        0.7*x*x - 0.4*y*y + 0.2*x*y
    }).collect::<Vec<_>>()).collect::<Vec<_>>();
    let function = func_interp(&values, 3, 2, &U, &V)?;
    let mut row = function.u_knots().to_vec();
    row.extend_from_slice(function.v_knots());
    for i in 0..5 {
        for j in 0..4 {
            row.push(function.value(i, j)?);
        }
    }
    print_row("surface-fit-scalar-net", row);
    let mut eval = Vec::new();
    for (u, v) in [(-2., -1.), (-0.4, 0.2), (0.61, 1.4), (3., 2.)] {
        eval.push(function.eval(u, v, Side::Left, Side::Left)?);
    }
    print_row("surface-fit-scalar-eval", eval);

    let plane = (0..9).map(|i| (0..7).map(|j| {
        let (x, y) = (f64::from(i), f64::from(j));
        Vec3::new(x, 2.*y, 0.5*x-y)
    }).collect()).collect::<Vec<Vec<_>>>();
    let least_squares = lst_sq_approx(&plane, 5, 4, 3, 2, ParamMethod::ChordLength)?;
    emit("surface-fit-plane", &least_squares, false);
    let least_squares = lst_sq_approx(&grid(8, 6), 4, 3, 3, 2, ParamMethod::Uniform)?;
    emit("surface-fit-freeform", &least_squares, false);
    let ruled = lst_sq_approx(&plane, 1, 3, 1, 2, ParamMethod::Uniform)?;
    emit("surface-fit-ruled", &ruled, false);

    print_row("surface-fit-refusals", [
        param_values(&collapsed, ParamMethod::ChordLength).is_err(),
        interp_given_knots(&points, &U, &V, &kv, &kv, 3, 2).is_err(),
        func_interp(&values, 5, 2, &U, &V).is_err(),
        lst_sq_approx(&plane, 9, 3, 2, 2, ParamMethod::Uniform).is_err(),
    ].map(|value| f64::from(u8::from(value))));
    Ok(())
}

fn grid(rows: usize, columns: usize) -> Vec<Vec<Vec3>> {
    (0..rows).map(|i| (0..columns).map(|j| {
        let (x, y) = (i as f64, j as f64);
        Vec3::new(x + 0.1*y, y + 0.04*x, 0.1*x*x - 0.08*y*y + 0.04*x*y + 0.03*(x+y).sin())
    }).collect()).collect()
}

fn emit(key: &str, surface: &Surface, homogeneous: bool) {
    let mut row = surface.u_knots().to_vec();
    row.extend_from_slice(surface.v_knots());
    for point in surface.cpts().iter().flatten() {
        row.extend([point.x, point.y, point.z]);
        if homogeneous {
            row.push(point.w);
        }
    }
    print_row(key, row);
}
