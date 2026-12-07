use std::error::Error;

use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::geom::Rectangle;
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::nurbs::srf_basic::{Direction, Surface};
use solidcore::nurbs::srf_tool::{p1, p2, p3, p4};

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    for (name, rational) in [("poly", false), ("rational", true)] {
        let surface = sample(rational, 0.4)?;
        let refined = p1::insert_knot(&surface, 0.7, 2, Direction::U)?;
        let refined = p1::insert_knots(&refined, &[0.25, 0.8], Direction::V)?;
        emit_surface(&format!("surface-edit-{name}-refined"), &refined)?;
        let (lower, upper) = p1::split(&surface, 0.6, Direction::U)?;
        emit_surface(&format!("surface-edit-{name}-split-u-low"), &lower)?;
        emit_surface(&format!("surface-edit-{name}-split-u-high"), &upper)?;
        let (lower, upper) = p1::split(&surface, 0.5, Direction::V)?;
        emit_surface(&format!("surface-edit-{name}-split-v-low"), &lower)?;
        emit_surface(&format!("surface-edit-{name}-split-v-high"), &upper)?;
        let part = p1::extract_patch(&surface, Rectangle::new(0.2, 0.8, 0.1, 0.9))?;
        emit_surface(&format!("surface-edit-{name}-extract"), &part)?;
        emit_curve(&format!("surface-edit-{name}-iso-u"), &p1::extract_iso_crv(&surface, 0.33, Direction::U)?);
        emit_curve(&format!("surface-edit-{name}-iso-v"), &p1::extract_iso_crv(&surface, 0.6, Direction::V)?);

        let patches = p1::decompose_to_bez(&surface)?;
        assert_eq!(patches.len(), 2);
        for (i, row) in patches.iter().enumerate() {
            assert_eq!(row.len(), 2);
            for (j, patch) in row.iter().enumerate() {
                emit_surface(&format!("surface-edit-{name}-patch-{i}{j}"), patch)?;
            }
        }

        let u = p2::elevate_degree(&surface, 1, Direction::U)?;
        let v = p2::elevate_degree(&surface, 2, Direction::V)?;
        emit_surface(&format!("surface-edit-{name}-elevated-u"), &u)?;
        emit_surface(&format!("surface-edit-{name}-elevated-v"), &v)?;
        let refined = p1::insert_knot(&u, 0.7, 2, Direction::U)?;
        let restored = p2::remove_knot_conditional(&refined, 0.7, 3, 1e-9, Direction::U)?;
        emit_surface(&format!("surface-edit-{name}-restored"), &restored.surface)?;
        let refused = p2::remove_knot_conditional(&surface, 0.4, 1, 1e-12, Direction::U)?;
        print_row(&format!("surface-edit-{name}-removals"), [restored.removed as f64, refused.removed as f64]);

        let inserted = p1::insert_knot(&surface, 0.7, 1, Direction::U)?;
        print_row(&format!("surface-edit-{name}-residuals"), [
            p2::remove_one_knot(&surface, 4, 1, 1, 2, Direction::U, f64::MAX)?,
            p2::remove_one_knot(&surface, 3, 1, 0, 4, Direction::V, f64::MAX)?,
            p2::remove_one_knot(&inserted, 5, 1, 0, 3, Direction::U, f64::MAX)?,
        ]);
    }

    let original = sample(false, 0.4)?;
    let refined = p1::insert_knots(&original, &[0.2, 0.7, 0.7], Direction::U)?;
    let refined = p1::insert_knots(&refined, &[0.25, 0.8], Direction::V)?;
    let protected = p4::remove_knots_constrained(&refined, Some(&[0., 0., 0.2, 0.7]), Some(&[0., 0.8, 1.]), 1e-9, Direction::UV)?;
    emit_surface("surface-edit-protected", &protected)?;
    let all = p3::remove_all_knots(&refined, 1e-9, Direction::UV)?;
    emit_surface("surface-edit-unconstrained", &all)?;

    let second = compatibility_partner()?;
    for key in ["both", "u", "v", "near"] {
        let mut group = [original.clone(), if key == "near" { sample(false, 0.4 + 4e-9)? } else { second.clone() }];
        match key {
            "u" => p3::make_compatible(&mut group, Direction::U)?,
            "v" => p3::make_compatible(&mut group, Direction::V)?,
            _ => p4::make_compatible_uv(&mut group)?,
        }
        for (index, surface) in group.iter().enumerate() {
            emit_surface(&format!("surface-edit-compatible-{key}-{index}"), surface)?;
        }
    }
    print_row("surface-edit-refusals", [
        p1::insert_knot(&original, 0., 1, Direction::U).is_err(),
        p1::insert_knot(&original, 0.4, 3, Direction::U).is_err(),
        p1::extract_patch(&original, Rectangle::new(0.5, 0.5, 0., 1.)).is_err(),
        p2::remove_one_knot(&original, 3, 1, 0, 9, Direction::V, -1.).is_err(),
        p4::make_compatible_uv(&mut []).is_err(),
    ].map(|flag| u8::from(flag) as f64));
    Ok(())
}

fn sample(rational: bool, knot: f64) -> Result<Surface, Box<dyn Error>> {
    let net = (0..5).map(|i| (0..4).map(|j| {
        let (x, y) = (f64::from(i), f64::from(j));
        control(x, y, (x * 0.7 - y * 0.3).sin(), if rational { 1. + f64::from((i + 2*j) % 5) / 4. } else { NOW })
    }).collect()).collect();
    Ok(Surface::new(net, 3, 2, vec![0., 0., 0., 0., knot, 1., 1., 1., 1.], vec![0., 0., 0., 0.5, 1., 1., 1.])?)
}

fn compatibility_partner() -> Result<Surface, Box<dyn Error>> {
    let net = (0..4).map(|i| (0..3).map(|j| {
        let (x, y) = (f64::from(i), f64::from(j));
        control(x, y, 1. + x*x*0.2 - y*0.4, 1. + f64::from((i+j) % 3) / 4.)
    }).collect()).collect();
    Ok(Surface::new(net, 2, 1, vec![2., 2., 2., 3.5, 5., 5., 5.], vec![-2., -2., 0., 2., 2.])?)
}

fn control(x: f64, y: f64, z: f64, w: f64) -> CPoint {
    if w == NOW { CPoint::new(x, y, z, NOW) } else { CPoint::new(x*w, y*w, z*w, w) }
}

fn weights(point: CPoint) -> [f64; 4] {
    let q = point.to_euclid();
    [q.x, q.y, q.z, if point.w == NOW { 1. } else { point.w }]
}

fn emit_curve(key: &str, curve: &Curve) {
    let mut row = vec![curve.degree() as f64, curve.knots().len() as f64];
    row.extend(curve.knots());
    for &point in curve.cpts() { row.extend(weights(point)); }
    print_row(key, row);
}

fn emit_surface(key: &str, surface: &Surface) -> Result<(), Box<dyn Error>> {
    let u = surface.u_knots();
    let v = surface.v_knots();
    let rational = (0..=surface.n()).any(|i| surface.cpt(i, 0).is_ok_and(|point| point.w != NOW));
    let mut row = vec![surface.p() as f64, surface.q() as f64, u.len() as f64, v.len() as f64, u8::from(rational) as f64];
    row.extend(u);
    row.extend(v);
    for i in 0..=surface.n() {
        for j in 0..=surface.m() { row.extend(weights(surface.cpt(i, j)?)); }
    }
    let bounds = surface.parameter_bounds();
    for s in [0., 0.23, 0.62, 1.] {
        for t in [0., 0.29, 0.78, 1.] {
            let point = surface.eval(bounds.ul + (bounds.ur-bounds.ul)*s, bounds.vb + (bounds.vt-bounds.vb)*t, Side::Left, Side::Left)?;
            row.extend(point.to_array());
        }
    }
    print_row(key, row);
    Ok(())
}
