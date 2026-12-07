// Compares SolidCore's seam retry operations and SSI chart preparation.

use std::error::Error;

use solidcore::{
    Kernel, Vec3,
    blend::fillet_geom::{p1::{check_seam_on, check_seam_out}, p6::move_tsp},
    geom::{extent2d::Extent2d, vector2d::Vec2},
    intersect::surface_intersector::p1::TsectPnt,
    nurbs::{b_spline_surface::{BSplineSurface, p1::SurfParamType}, math::CPoint, srf_basic},
    surface::{plane::Plane, surface::Surface},
};
use ssi::Patch;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    emit_retries("closed-retries", true)?;
    emit_retries("open-retries", false)?;

    let multi = multispan();
    emit_patch("multi-patch", &multi)?;
    let clipped = solidcore_ssi::patch::patch(&kernel, &kernel_surface(&multi)?,
        &Extent2d::from_bounds(0.2, -0.5, 0.8, 1.0))?;
    emit_patch("clipped-patch", &clipped)?;
    let mut closed = Patch { u_degree: 1, v_degree: 1, u_count: 3, v_count: 2,
        poles: vec![[0., 0., 0.], [0., 1., 0.], [1., 0., 0.], [1., 1., 0.3], [0., 0., 0.], [0., 1., 0.]],
        weights: Some(vec![1., 2., 0.8, 1.1, 1., 2.]), u_knots: vec![0., 0., 1., 2., 2.],
        v_knots: vec![0., 0., 1., 1.], analytic: None };
    emit_patch("closed-patch", &closed)?;
    closed.weights.as_mut().unwrap()[4] = 1.2;
    emit_patch("weight-mismatch", &closed)?;
    closed.poles[1] = [0., 0., 0.];
    emit_patch("pole-patch", &closed)
}

fn multispan() -> Patch {
    let mut poles = Vec::new();
    let mut weights = Vec::new();
    for (i, x) in [0., 0.25, 0.62, 1.].into_iter().enumerate() {
        for (j, y) in [-1., 0., 2.].into_iter().enumerate() {
            poles.push([x, y, 0.1 * (i * i) as f64 + 0.12 * j as f64]);
            weights.push(1. + 0.1 * (i + j) as f64);
        }
    }
    Patch { u_degree: 2, v_degree: 1, u_count: 4, v_count: 3, poles, weights: Some(weights),
        u_knots: vec![0., 0., 0., 0.55, 1., 1., 1.], v_knots: vec![-1., -1., 0., 2., 2.], analytic: None }
}

fn kernel_surface(patch: &Patch) -> Result<Surface, Box<dyn Error>> {
    let net = patch.poles.chunks_exact(patch.v_count).enumerate().map(|(i,row)| row.iter().enumerate().map(|(j,&[x,y,z])| {
        let w = patch.weights.as_ref().unwrap()[i * patch.v_count + j];
        CPoint::new(x * w, y * w, z * w, w)
    }).collect()).collect();
    Ok(Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(net,
        patch.u_degree, patch.v_degree, patch.u_knots.clone(), patch.v_knots.clone())?, false)))
}

fn emit_patch(name: &str, patch: &Patch) -> Result<(), Box<dyn Error>> {
    let [u, v] = patch.closed();
    let cells = patch.bezier_pieces(0)?;
    print!("{name}\t{}\t{}\t{}\t{}", cells.len(), u8::from(u), u8::from(v), u8::from(patch.has_collapsed_edge()));
    for cell in cells {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{}\t{}", cell.u0, cell.u1, cell.v0, cell.v1,
            u8::from(cell.above[0]), u8::from(cell.above[1]));
        for (s, t) in [(0., 0.), (0.31, 0.72), (1., 1.)] {
            let [x,y,z] = cell.evaluate(s,t).point;
            print!("\t{x:.17e}\t{y:.17e}\t{z:.17e}");
        }
        for [x, y, z, w] in cell.c {
            print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{w:.17e}", x/w, y/w, z/w);
        }
    }
    println!();
    Ok(())
}

fn emit_retries(name: &str, closed: bool) -> Result<(), Box<dyn Error>> {
    let mut plane = Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1.,1.), &Extent2d::from_bounds(0.,0.,2.,3.));
    plane.make_nurb()?;
    let chart = Surface::from(plane);
    let input = [(2., -1., [2., 1.5], [1., 3.]), (0.25, -1., [-0.25, 0.5], [2.4, 0.]), (1., 1., [0., 3.], [0.25, 3.])];
    let order = if closed { [2,0,1] } else { [1,2,0] };
    let closures = [SurfParamType::Both, SurfParamType::V];
    let mut work = Vec::new();
    for i in order {
        let (x, tangent, [u,v], [s,t]) = input[i];
        let mut witness = TsectPnt::new();
        witness.curve_pv = [Vec3::new(x,0.,0.), Vec3::new(tangent,0.,0.)];
        witness.uv_curve_pv[0][0] = Vec2::new(u,v);
        witness.uv_curve_pv[1][0] = Vec2::new(s,t);
        for (side, closure) in closures.into_iter().enumerate() {
            let _ = check_seam_out(&chart, &mut witness.uv_curve_pv[side][0], 1e-12, closure);
        }
        work.push(witness);
    }

    let mut snapshots = vec![work.clone()];
    work[1].uv_curve_pv[1][0].x = 0.9;
    for (side, closure) in closures.into_iter().enumerate() {
        for (from, to) in [(0,2), (2,0)] {
            if check_seam_on(&chart, &mut work[from].uv_curve_pv[side][0], 1e-8, closure) {
                if !closed {
                    move_tsp(&mut work, from, to, |point| Ok(point.clone()))?;
                }
                snapshots.push(work.clone());
            }
        }
    }
    print!("{name}\t{}", snapshots.len());
    for attempt in snapshots {
        for point in attempt {
            let (first, second) = (point.uv_curve_pv[0][0], point.uv_curve_pv[1][0]);
            print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
                point.curve_pv[0].x, first.x, first.y, second.x, second.y);
        }
    }
    println!();
    Ok(())
}
