use ssi::{
    Curve, CurvePoint, Param,
    piece::{V3, dot, norm, sub},
};
use solidcore::{
    Kernel,
    geom::{extent2d::Extent2d, vector2d::Vec2},
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::surface::Surface,
};
use std::collections::HashMap;
use std::error::Error;

struct Ctx {
    link: f64,
    resolution: f64,
}

include!(concat!(env!("OUT_DIR"), "/ssi_arc_assembly.rs"));

fn main() -> Result<(), Box<dyn Error>> {
    emit("scrambled", &[
        &[[1.,0.,0.], [1.5,0.,0.], [2.,0.,0.]],
        &[[2.,0.,0.], [2.5,0.,0.], [3.,0.,0.]],
        &[[0.,0.,0.], [0.5,0.,0.], [1.,0.,0.]],
    ], &[]);
    emit("twins", &[
        &[[-1.,0.,0.], [0.,1.,0.], [1.,0.,0.]],
        &[[1.,0.,0.], [0.,1.,0.], [-1.,0.,0.]],
        &[[-1.,0.,0.], [0.,-1.,0.], [1.,0.,0.]],
    ], &[]);
    let out: Vec<V3> = (0..=20).map(|k| {
        let x = f64::from(k) / 20.;
        [x, x*x, 0.]
    }).collect();
    let mut folded = out.clone();
    folded.extend(out.iter().rev().skip(1));
    emit("unfold", &[&folded], &[]);
    let circle: Vec<V3> = (0..=40).map(|k| {
        let a = std::f64::consts::TAU * f64::from(k) / 40.;
        [a.cos(), a.sin(), 0.]
    }).collect();
    emit("closed-unfolded", &[&circle], &[]);
    emit("closed-joined", &[
        &[[1.,0.,0.], [0.,1.,0.], [-1.,0.,0.]],
        &[[-1.,0.,0.], [0.,-1.,0.], [1.,0.,0.]],
    ], &[]);
    emit("junction", &[
        &[[0.,0.,0.], [0.2,0.,0.], [1.,0.,0.]],
        &[[0.,1.,0.], [0.,0.2,0.], [0.,0.,0.]],
        &[[0.,0.,0.], [-0.2,0.,0.], [-1.,0.,0.]],
        &[[0.,0.,0.], [0.,-0.2,0.], [0.,-1.,0.]],
        &[[0.,0.,0.], [0.,0.,0.0001]],
    ], &[[0.,0.,0.]]);
    emit("neighboring-buckets", &[
        &[[-1.,0.,0.], [-1e-9,0.,0.]],
        &[[1e-9,0.,0.], [1.,0.,0.]],
        &[[1.0001,0.,0.], [2.,0.,0.]],
    ], &[]);
    regular_cases()?;
    Ok(())
}

fn regular_cases() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let unit = Extent2d::from_points(Vec2::ZERO, Vec2::new(1., 1.));
    let square = Extent2d::from_points(Vec2::new(-1., -1.), Vec2::new(1., 1.));
    let uv = [0., 0., 0., 1., 1., 1.];
    let wide = [-1., -1., -1., 1., 1., 1.];
    let parabola = spline(2, 1, &uv, &[0., 0., 1., 1.], |i, j| {
        [i as f64 / 2., if i == 2 { 1. } else { 0. }, j as f64]
    })?;
    let graph = spline(2, 2, &wide, &wide, |i, j| {
        let q = [1., -1., 1.];
        [i as f64 - 1., j as f64 - 1., 0.2 + 0.1 * (q[i] + q[j])]
    })?;
    emit_regular(&k, "regular-graph", (&parabola, &unit), (&graph, &square))?;
    let clipped_a = Extent2d::from_points(Vec2::new(0.2, 0.15), Vec2::new(0.9, 0.5));
    let clipped_b = Extent2d::from_points(Vec2::new(-0.8, -0.8), Vec2::new(0.65, 0.8));
    emit_regular(&k, "regular-clipped", (&parabola, &clipped_a), (&graph, &clipped_b))?;

    let bowl = spline(2, 2, &wide, &wide, |i, j| {
        let q = [1., -1., 1.];
        [i as f64 - 1., j as f64 - 1., q[i] + q[j]]
    })?;
    let linear = [-1., -1., 1., 1.];
    for (name, elevation) in [("regular-closed", 0.36), ("regular-empty", 3.)] {
        let plane = spline(1, 1, &linear, &linear, |i, j| [2. * i as f64 - 1., 2. * j as f64 - 1., elevation])?;
        emit_regular(&k, name, (&bowl, &square), (&plane, &square))?;
    }
    let ring = [[1.,0.], [1.,1.], [0.,1.], [-1.,1.], [-1.,0.], [-1.,-1.], [0.,-1.], [1.,-1.], [1.,0.]];
    let net = ring.iter().enumerate().map(|(i, &[x,y])| {
        let w = if i % 2 == 0 { 1. } else { 0.5_f64.sqrt() };
        vec![CPoint::new(x*w, y*w, 0., w), CPoint::new(x*w, y*w, w, w)]
    }).collect();
    let cylinder = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(net, 2, 1,
        vec![0.,0.,0.,1.,1.,2.,2.,3.,3.,4.,4.,4.], vec![0.,0.,1.,1.])?, false));
    let cylinder_domain = Extent2d::from_points(Vec2::ZERO, Vec2::new(4., 1.));
    let wide_plane_domain = Extent2d::from_points(Vec2::new(-2., -2.), Vec2::new(2., 2.));
    let wide_linear = [-2., -2., 2., 2.];
    let plane = spline(1, 1, &wide_linear, &wide_linear, |i, j| [4. * i as f64 - 2., 4. * j as f64 - 2., 0.2])?;
    emit_regular(&k, "regular-rational-seam", (&cylinder, &cylinder_domain), (&plane, &wide_plane_domain))?;
    Ok(())
}

fn spline(p: usize, q: usize, u: &[f64], v: &[f64], pole: impl Fn(usize, usize) -> [f64; 3]) -> Result<Surface, Box<dyn Error>> {
    let net = (0..=p).map(|i| (0..=q).map(|j| {
        let [x,y,z] = pole(i,j);
        CPoint::new(x,y,z,1.)
    }).collect()).collect();
    Ok(Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(net, p, q, u.to_vec(), v.to_vec())?, false)))
}

fn emit_regular(k: &Kernel, name: &str, a: (&Surface, &Extent2d), b: (&Surface, &Extent2d)) -> Result<(), Box<dyn Error>> {
    let section = solidcore_ssi::global_surface_intersect(k, a.0, a.1, b.0, b.1, Some(1e-6), Some(0.02))?.curves;
    print!("{name}\t{}", section.curves_3d.len());
    for (i, curve) in section.curves_3d.iter().enumerate() {
        let uv = section.surface1_uv_curves[i].as_ref().ok_or("missing first UV curve")?;
        let st = section.surface2_uv_curves[i].as_ref().ok_or("missing second UV curve")?;
        let range = curve.natural_interval();
        for f in [0., 0.12, 0.35, 0.61, 0.87, 1.] {
            let t = range.min() + f * range.length();
            let p = curve.evaluate_point(k, t)?;
            let q = uv.evaluate_point(k, t)?;
            let r = st.evaluate_point(k, t)?;
            for value in [p.x, p.y, p.z, q.x, q.y, r.x, r.y] {
                print!("\t{value:.17e}");
            }
        }
    }
    println!();
    Ok(())
}

fn emit(name: &str, arcs: &[&[V3]], junctions: &[V3]) {
    let arcs = arcs.iter().enumerate().map(|(patch, arc)| arc.iter().map(|&p| {
        CurvePoint { p, a: Param { patch, u: p[0] + patch as f64, v: p[1] },
            b: Param { patch: patch + 10, u: p[2], v: p[0] - patch as f64 } }
    }).collect()).collect();
    let curves = join_arcs(arcs, junctions, &Ctx { link: 1e-8, resolution: 1e-3 });
    print!("{name}\t{}", curves.len());
    for curve in curves {
        print!("\t{}\t{}", u8::from(curve.closed), curve.points.len());
        for point in curve.points {
            for value in [point.p[0], point.p[1], point.p[2], point.a.patch as f64, point.a.u, point.a.v,
                point.b.patch as f64, point.b.u, point.b.v] {
                print!("\t{value:.17e}");
            }
        }
    }
    println!();
}
