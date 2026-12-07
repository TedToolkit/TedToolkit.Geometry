// Observes SolidCore's fillet cap and spline intersection trace refinement.

use std::error::Error;

use solidcore::{
    Kernel, Vec3,
    blend::fillet_geom::p1::join_verts_by_capping,
    curve::{curve::Curve, line::Line},
    nurbs::{b_spline_surface::BSplineSurface, b_spline_surface_n_lib::p2::OrientType,
        math::{CPoint, NOW}, srf_basic},
    surface::surface::Surface,
};
use ssi::{Curve as Trace, CurvePoint, Intersection, Param, Patch, Stats, densify, shapes};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    emit_caps()?;
    let plane = shapes::plane([0., 0., 0.2], [1., 0., 0.], [0., 1., 0.], [-2., 2.], [-2., 2.]);
    let parabola = |u: f64, patch| witness([u, u * u, 0.2], patch, u, 0.2);
    emit_trace("open", &[curtain(0., 1.)], &plane,
        vec![parabola(0.1, 0), parabola(0.45, 0), parabola(0.9, 0)], false, 0.12)?;
    emit_trace("cross-chart", &[curtain(0., 0.5), curtain(0.5, 1.)], &plane,
        vec![parabola(0.1, 0), parabola(0.9, 1)], false, 0.15)?;
    emit_trace("tangent", std::slice::from_ref(&plane), &plane,
        vec![witness([0.1, 0.2, 0.2], 0, 0.1, 0.2), witness([0.9, 0.8, 0.2], 0, 0.9, 0.8)], false, 0.01)?;

    let axes = [[1., 0.], [0., 1.], [-1., 0.], [0., -1.]];
    let patches = (0..4).map(|i| quarter(axes[i], axes[(i + 1) % 4])).collect::<Vec<_>>();
    let diagonal = 0.5f64.sqrt();
    let points = (0..4).map(|i| {
        let (a, b) = (axes[i], axes[(i + 1) % 4]);
        witness([diagonal * (a[0] + b[0]), diagonal * (a[1] + b[1]), 0.2], i, 0.5, 0.2)
    }).collect();
    emit_trace("closed", &patches, &plane, points, true, 0.43)
}

fn curtain(a: f64, b: f64) -> Patch {
    let poles = [[a, a * a], [(a + b) / 2., a * b], [b, b * b]].into_iter()
        .flat_map(|[x, y]| [[x, y, 0.], [x, y, 1.]]).collect();
    patch(poles, None, [a, b])
}

fn quarter(a: [f64; 2], b: [f64; 2]) -> Patch {
    let poles = [a, [a[0] + b[0], a[1] + b[1]], b].into_iter()
        .flat_map(|[x, y]| [[x, y, 0.], [x, y, 1.]]).collect();
    let w = 0.5f64.sqrt();
    patch(poles, Some(vec![1., 1., w, w, 1., 1.]), [0., 1.])
}

fn patch(poles: Vec<[f64; 3]>, weights: Option<Vec<f64>>, [a, b]: [f64; 2]) -> Patch {
    Patch { u_degree: 2, v_degree: 1, u_count: 3, v_count: 2, poles, weights,
        u_knots: vec![a, a, a, b, b, b], v_knots: vec![0., 0., 1., 1.], analytic: None }
}

fn witness(p: [f64; 3], patch: usize, u: f64, v: f64) -> CurvePoint {
    CurvePoint { p, a: Param { patch, u, v }, b: Param { patch: 0, u: p[0], v: p[1] } }
}

fn emit_trace(name: &str, first: &[Patch], second: &Patch, points: Vec<CurvePoint>, closed: bool, turn: f64)
    -> Result<(), Box<dyn Error>> {
    let mut result = Intersection { curves: vec![Trace { closed, points }], points: vec![], vertices: vec![], stats: Stats::default() };
    densify(&mut result, first, std::slice::from_ref(second), turn)?;
    let points = &result.curves[0].points;
    print!("{name}\t{}", points.len());
    for q in points {
        let [x, y, z] = q.p;
        print!("\t{}\t{}\t{x:.17e}\t{y:.17e}\t{z:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            q.a.patch, q.b.patch, q.a.u, q.a.v, q.b.u, q.b.v);
    }
    println!();
    Ok(())
}

fn emit_caps() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let source = curtain(0., 1.);
    let net = source.poles.chunks_exact(2).map(|pair| {
        pair.iter().map(|&[x,y,z]| CPoint::new(x, y, z, NOW)).collect()
    }).collect();
    let surface = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(net, 2, 1, source.u_knots, source.v_knots)?, false));
    for (name, a, b, lower) in [
        ("upper-cap", [0.2, 0.15], [0.7, 0.85], false),
        ("lower-cap", [0., 0.85], [0.4, 0.1], true),
        ("one-leg-cap", [0.00000025, 0.15], [0., 0.9], true),
        ("empty-cap", [0., 0.5], [0., 0.5], true),
    ] {
        let p = Vec3::new(a[0], a[1], 0.);
        let q = Vec3::new(b[0], b[1], 0.);
        let interior = Vec3::new(0.5, 0.5, 0.);
        let (start, end, orientation) = if lower { (p, interior, OrientType::Opposite) }
            else { (interior, p, OrientType::Same) };
        let c1 = Curve::from(Line::create_line_segment(2, start, end, None)?);
        let c2 = Curve::from(Line::create_line_segment(2, q, interior, None)?);
        let (mut spatial, mut uv, mut orientations) = (Vec::new(), Vec::new(), Vec::new());
        join_verts_by_capping(&k, 1e-8, &surface, &c1, orientation, &c2, OrientType::Opposite,
            &mut spatial, &mut uv, &mut orientations)?;
        print!("{name}\t{}", spatial.len());
        for (space, parameters) in spatial.iter().zip(&uv) {
            let a_domain = space.natural_interval();
            let b_domain = parameters.natural_interval();
            for f in [0., 0.5, 1.] {
                let p = space.evaluate_point(&k, a_domain.min() + f * a_domain.length())?;
                let uv = parameters.evaluate_point(&k, b_domain.min() + f * b_domain.length())?;
                print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z, uv.x, uv.y);
            }
        }
        println!();
    }
    Ok(())
}
