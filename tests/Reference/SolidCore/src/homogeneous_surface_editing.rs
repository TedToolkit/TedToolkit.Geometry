use std::error::Error;

use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::geom::Rectangle;
use solidcore::nurbs::math::CPoint;
use solidcore::nurbs::nurbs_srf::decompose_srf;
use solidcore::nurbs::srf_basic::{Direction, Surface};
use solidcore::nurbs::srf_tool::{p1, p2};

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let net = (0..4).map(|i| (0..3).map(|j| CPoint::new(
        f64::from(i + 2*j), f64::from(2*i - j), f64::from((i+j) % 3), f64::from((2*i+j) % 5 - 2) / 2.,
    )).collect()).collect();
    let source = Surface::new(net, 2, 1, vec![0., 0., 0., 0.4, 1., 1., 1.], vec![0., 0., 0.55, 1., 1.])?;
    let refined = p1::insert_knots(&source, &[0.4, 0.73], Direction::U)?;
    let refined = p1::insert_knots(&refined, &[0.25], Direction::V)?;
    emit_surface("homogeneous-edit-refined", &refined)?;
    for (key, t, axis) in [("u", 0.62, Direction::U), ("v", 0.55, Direction::V)] {
        let (lower, upper) = p1::split(&source, t, axis)?;
        emit_surface(&format!("homogeneous-edit-split-{key}-lower"), &lower)?;
        emit_surface(&format!("homogeneous-edit-split-{key}-upper"), &upper)?;
        emit_surface(&format!("homogeneous-edit-elevate-{key}"), &p2::elevate_degree(&source, 2, axis)?)?;
        emit_surface(&format!("homogeneous-edit-reverse-{key}"), &source.reversed(axis)?)?;
    }
    emit_surface("homogeneous-edit-extract", &p1::extract_patch(&source, Rectangle::new(0.17, 0.89, 0.1, 0.8))?)?;
    emit_curve("homogeneous-edit-fixed-u", &p1::extract_iso_crv(&source, 0.63, Direction::V)?);
    emit_curve("homogeneous-edit-fixed-v", &p1::extract_iso_crv(&source, 0.33, Direction::U)?);
    emit_curve("homogeneous-edit-fixed-boundary", &p1::extract_iso_crv(&source, 0., Direction::V)?);

    for (i, pieces) in decompose_srf(&source)?.iter().enumerate() {
        for (j, piece) in pieces.iter().enumerate() {
            emit_surface(&format!("homogeneous-edit-patch-{i}{j}"), piece)?;
        }
    }
    let mut swapped = source.clone();
    swapped.swap_uv();
    emit_surface("homogeneous-edit-swap", &swapped)?;
    let mut mapped = source;
    mapped.reparam(2., 5., -3., 1.)?;
    emit_surface("homogeneous-edit-reparam", &mapped)?;
    Ok(())
}

fn emit_surface(key: &str, surface: &Surface) -> Result<(), Box<dyn Error>> {
    let mut row = vec![surface.p() as f64, surface.q() as f64, surface.u_knots().len() as f64, surface.v_knots().len() as f64];
    row.extend(surface.u_knots());
    row.extend(surface.v_knots());
    for i in 0..=surface.n() {
        for j in 0..=surface.m() { row.extend(surface.cpt(i, j)?.to_array()); }
    }
    print_row(key, row);
    Ok(())
}

fn emit_curve(key: &str, curve: &Curve) {
    let mut row = vec![curve.degree() as f64, curve.knots().len() as f64];
    row.extend(curve.knots());
    row.extend(curve.cpts().iter().flat_map(|point| point.to_array()));
    print_row(key, row);
}
