use std::error::Error;

use solidcore::nurbs::bezier::{self, ExtendAt};
use solidcore::nurbs::math::{CPoint, RealMatrix};
use solidcore::nurbs::srf_basic::{Direction, Surface};

use super::portable_sweep_faces::print_row;

const CUBIC: [CPoint; 4] = [CPoint::new(0., 0., 0., 1.), CPoint::new(1., 2., 0., 0.5),
    CPoint::new(3., 0., 1., -0.25), CPoint::new(4., 1., 2., 2.)];

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let mut basis = Vec::new();
    for t in [0., 0.19, 0.5, 0.81, 1.] {
        for i in 0..=6 {
            basis.push(bezier::eval_one_basis(6, i, t)?);
        }
    }
    print_row("bezier-basis", basis);

    let elevation = bezier::elevation_matrix(3, 2)?;
    let product = bezier::product_matrix(3, 2)?;
    let mut rows = Vec::new();
    for i in 0usize..=5 {
        for j in i.saturating_sub(2)..=i.min(3) {
            let value = elevation.get(i, j)?;
            assert_eq!(value, product.get(i, j)?);
            rows.push(value);
        }
    }
    print_row("bezier-weights", rows);
    let mut coeffs = [0.; 3];
    bezier::func_multiply_func(&[1., 1.], 1, &[2., 4.], 1, &RealMatrix::null(), 0, 2, &mut coeffs)?;
    print_row("bezier-scalar-product", coeffs);

    let mut elevated = [CPoint::ZERO; 6];
    bezier::elevate_degree(&CUBIC, 3, 2, &RealMatrix::null(), 0, 5, &mut elevated)?;
    emit("bezier-elevated", &elevated);
    let (left, right) = bezier::split(&CUBIC, 3, 0.37)?;
    emit("bezier-split-left", &left);
    emit("bezier-split-right", &right);

    for (key, degree, controls) in [
        ("odd", 3, &CUBIC[..]),
        ("even", 4, &[CUBIC[0], CUBIC[1], CPoint::new(-1., 5., 2., -0.75), CUBIC[2], CUBIC[3]][..]),
    ] {
        let result = bezier::reduce_degree(controls, degree, &bezier::degree_reduce_coefs(degree)?)?;
        print_row(&format!("bezier-reduce-{key}"), [result.err].into_iter().chain(result.qw.iter().flat_map(|p| p.to_array())));
    }

    for (name, side) in [("start", ExtendAt::Start), ("end", ExtendAt::End)] {
        emit(&format!("bezier-continue-{name}"), &bezier::crv_extend(&CUBIC, 3, side, false)?);
        emit(&format!("bezier-reflect-{name}"), &bezier::crv_extend(&CUBIC, 3, side, true)?);
    }
    let high: Vec<_> = (0..18).map(|i| CPoint::new(f64::from(i), f64::from(i % 3), f64::from(i % 5), 1.)).collect();
    emit("bezier-continue-high", &bezier::crv_extend(&high, 17, ExtendAt::End, false)?);

    let w = std::f64::consts::FRAC_1_SQRT_2;
    let parabola = [CPoint::new(0., 0., 0., 1.), CPoint::new(1., 1., 0., 1.), CPoint::new(2., 0., 0., 1.)];
    let arc = [CPoint::new(1., 0., 0., 1.), CPoint::new(w, w, 0., w), CPoint::new(0., 1., 0., 1.)];
    let mut lengths = Vec::new();
    for controls in [parabola, arc] {
        let measured = bezier::calc_arc_length(&controls, 2, 2e-5, 0.)?;
        lengths.extend([bezier::calc_length(&controls, 2, 1e-5)?, measured.len / 2., measured.eps / 2.]);
    }
    print_row("bezier-lengths", lengths);

    let net: Vec<Vec<CPoint>> = (0..3).map(|i| (0..4).map(|j|
        CPoint::new(f64::from(i), f64::from(j), f64::from((i + 2 * j) % 5), 1. + f64::from(i - j) / 4.)
    ).collect()).collect();
    let axis_knots = vec![2., 2., 2., 4., 4., 4.];
    let transverse = vec![0., 0., 0.3, 0.7, 1., 1.];
    for (key, dir, nu, nv) in [("u", Direction::U, 3, 4), ("v", Direction::V, 4, 3)] {
        let (source, pu, pv, ku, kv) = if dir == Direction::U {
            (net.clone(), 2, 1, axis_knots.clone(), transverse.clone())
        } else {
            ((0..4).map(|i| (0..3).map(|j| net[j][i]).collect()).collect(), 1, 2, transverse.clone(), axis_knots.clone())
        };
        let surface = Surface::new(source.clone(), pu, pv, ku, kv)?;
        let next = bezier::srf_extend_4d(&surface, dir, ExtendAt::End, false)?;
        let reflection = bezier::srf_extend_4d(&surface, dir, ExtendAt::Start, true)?;
        emit_surface(&format!("bezier-strip-continue-{key}"), &next, nu, nv)?;
        emit_surface(&format!("bezier-strip-reflect-{key}"), &reflection, nu, nv)?;

        let mut elevated = vec![vec![CPoint::ZERO; nv + usize::from(dir == Direction::V)]; nu + usize::from(dir == Direction::U)];
        for row in 0..4 {
            bezier::srf_elevate_degree(&source, 2, 1, &RealMatrix::null(), dir, 0, 3, row, &mut elevated)?;
        }
        print_row(&format!("bezier-strip-elevate-{key}"), elevated.iter().flatten().flat_map(|p| p.to_array()));
    }
    Ok(())
}

fn emit(key: &str, controls: &[CPoint]) {
    print_row(key, controls.iter().flat_map(|p| p.to_array()));
}

fn emit_surface(key: &str, surface: &Surface, nu: usize, nv: usize) -> Result<(), Box<dyn Error>> {
    let mut values = Vec::new();
    for u in 0..nu {
        for v in 0..nv {
            values.extend(surface.cpt(u, v)?.to_array());
        }
    }
    print_row(key, values);
    Ok(())
}
