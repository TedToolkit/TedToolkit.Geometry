// Build the pinned curve conversion against the original SSI types.
pub use solidcore_ssi::Error;
use solidcore::{Kernel, nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic}, surface::surface::Surface};
use ssi::{Curve, CurvePoint, Intersection, Param, Patch};
use ssi::piece::{Piece, loop_free, pieces_apart};
use std::error::Error as StdError;

#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-ssi/src/curves.rs"]
mod curves;

fn main() -> Result<(), Box<dyn StdError>> {
    let kernel = Kernel::default();
    let cylinder = curtain(false, 1.);
    let cone = curtain(true, 0.1);
    let steep = curtain(true, 1.);
    let flat = bilinear([[-2., -2., 0.2], [-2., 2., 0.2], [2., -2., 0.2], [2., 2., 0.2]]);
    let d = 0.5_f64.sqrt();
    let vertical = bilinear([[-2.*d, -2.*d, -2.], [-2.*d, -2.*d, 2.], [2.*d, 2.*d, -2.], [2.*d, 2.*d, 2.]]);
    let kink = Patch {
        u_degree: 1, v_degree: 1, u_count: 3, v_count: 2,
        poles: vec![[0., 0., 0.], [0., 0., 1.], [1., 0., 0.], [1., 0., 1.], [1., 1., 0.], [1., 1., 1.]],
        weights: None, u_knots: vec![0., 0., 1., 2., 2.], v_knots: vec![0., 0., 1., 1.], analytic: None,
    };
    let circle = |u| [u, 0.2];
    for (name, nodes, closed) in [
        ("seam-between", vec![3.84, 3.93, 0.06, 0.14], false),
        ("seam-at-sample", vec![3.84, 3.93, 0., 0.08, 0.14], false),
        ("knot", vec![0.85, 0.96, 1.04, 1.18], false),
        ("closed-seam", (0..50).map(|i| (0.35 + i as f64 * 0.08) % 4.).collect(), true),
    ] {
        emit(&kernel, name, &cylinder, &flat, nodes.into_iter().map(circle), closed, false)?;
    }

    emit(&kernel, "sharp-corner", &kink, &flat, [0.8, 0.96, 1.04, 1.18].into_iter().map(circle), false, false)?;
    emit(&kernel, "pole-between", &cone, &vertical, [[0.5,0.08], [0.5,0.04], [2.5,0.045], [2.5,0.09]], false, true)?;
    emit(&kernel, "pole-steep", &steep, &vertical, [[0.5,0.08], [0.5,0.04], [2.5,0.045], [2.5,0.09]], false, true)?;
    emit(&kernel, "pole-at-end", &cone, &vertical, [[0.5,1e-7], [0.5,0.04], [0.5,0.08]], false, true)?;
    let near = bilinear([[-2., -2., 0.004], [-2., 2., 0.004], [2., -2., 0.004], [2., 2., 0.004]]);
    emit(&kernel, "pole-near-miss", &cone, &near, (0..50).map(|i| [(0.35 + i as f64 * 0.08) % 4., 0.04]), true, false)?;
    let slope = bilinear([[-2., -2., -2.], [-2., 2., -2.], [2., -2., 2.], [2., 2., 2.]]);
    let offset = bilinear([[-2., -2., -1.8], [-2., 2., -1.8], [2., -2., 2.2], [2., 2., 2.2]]);
    let folded = bilinear([[0., 0., 0.], [0., 1., 0.], [1., 1., 0.], [1., 0., 0.]]);
    emit_cell("cell-cross", &flat, &vertical)?;
    emit_cell("cell-rational", &cylinder, &flat)?;
    emit_cell("cell-slab", &slope, &offset)?;
    emit_cell("cell-folded", &folded, &vertical)?;
    Ok(())
}

fn emit_cell(name: &str, a: &Patch, b: &Patch) -> Result<(), Box<dyn StdError>> {
    let first = a.bezier_pieces(0)?;
    let second = b.bezier_pieces(0)?;
    let (a, b) = (first.first().ok_or("missing first cell")?, second.first().ok_or("missing second cell")?);
    let classify = |pad| if pieces_apart(a, b, pad) { 1 } else if loop_free(a, b) { 2 } else { 0 };
    print!("{name}\t{}\t{}\t{:.17e}\t{:.17e}", classify(0.1), classify(0.2), a.extent(0), a.extent(1));
    if let Some(cone) = a.cone() {
        print!("\t1");
        for value in [cone.axis[0], cone.axis[1], cone.axis[2], cone.angle] {
            print!("\t{value:.17e}");
        }
    } else {
        print!("\t0\t0\t0\t0\t0");
    }
    for dir in 0..2 {
        let [low, high] = a.halves(dir);
        let print_half = |half: &Piece| {
            print!("\t{}\t{}", half.above[0] as u8, half.above[1] as u8);
            for coordinate in half.evaluate(0.5, 0.5).point {
                print!("\t{coordinate:.17e}");
            }
        };
        print!("\t{:.17e}", if dir == 0 { low.u1 } else { low.v1 });
        print_half(low);
        print_half(high);
    }
    println!();
    Ok(())
}

fn curtain(pole: bool, height: f64) -> Patch {
    let ring = [[1.,0.], [1.,1.], [0.,1.], [-1.,1.], [-1.,0.], [-1.,-1.], [0.,-1.], [1.,-1.], [1.,0.]];
    Patch {
        u_degree: 2, v_degree: 1, u_count: 9, v_count: 2,
        poles: ring.iter().flat_map(|&[x,y]| [if pole { [0.,0.,0.] } else { [x,y,0.] }, [x,y,height]]).collect(),
        weights: Some((0..18).map(|i| if i / 2 % 2 == 0 { 1. } else { 0.5_f64.sqrt() }).collect()),
        u_knots: vec![0.,0.,0.,1.,1.,2.,2.,3.,3.,4.,4.,4.], v_knots: vec![0.,0.,1.,1.], analytic: None,
    }
}

fn bilinear(poles: [[f64; 3]; 4]) -> Patch {
    Patch {
        u_degree: 1, v_degree: 1, u_count: 2, v_count: 2,
        poles: poles.to_vec(), weights: None, u_knots: vec![-2.,-2.,2.,2.], v_knots: vec![-2.,-2.,2.,2.], analytic: None,
    }
}

fn surface(patch: &Patch) -> Result<Surface, Box<dyn StdError>> {
    let net = patch.poles.chunks(patch.v_count).enumerate().map(|(u, row)| {
        row.iter().enumerate().map(|(v, &[x,y,z])| {
            let w = patch.weights.as_ref().map_or(1., |w| w[u * patch.v_count + v]);
            CPoint::new(x * w, y * w, z * w, w)
        }).collect()
    }).collect();
    Ok(Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(net, patch.u_degree, patch.v_degree,
        patch.u_knots.clone(), patch.v_knots.clone())?, false)))
}

fn emit(k: &Kernel, name: &str, a: &Patch, b: &Patch, uv: impl IntoIterator<Item = [f64; 2]>, closed: bool,
    vertical: bool) -> Result<(), Box<dyn StdError>> {
    let points = uv.into_iter().map(|[u,v]| {
        let p = a.evaluate(u, v).ok_or("invalid patch coordinates")?;
        let [x, y, z] = p;
        let (s, t) = if vertical { ((x + y) * 0.5_f64.sqrt(), z) } else { (x,y) };
        Ok(CurvePoint { p, a: Param { patch: 0, u, v }, b: Param { patch: 0, u: s, v: t } })
    }).collect::<Result<_, &str>>()?;
    let found = Intersection { curves: vec![Curve { points, closed }], points: vec![], vertices: vec![], stats: Default::default() };
    let section = curves::build(k, [&surface(a)?, &surface(b)?], [a,b], &found, 1e-7, 1e-6)?;
    print!("{name}\t{}", section.curves_3d.len());
    for (i, spatial) in section.curves_3d.iter().enumerate() {
        let uv = section.surface1_uv_curves[i].as_ref().ok_or("missing first UV curve")?;
        let st = section.surface2_uv_curves[i].as_ref().ok_or("missing second UV curve")?;
        let t = spatial.natural_interval();
        print!("\t{:.17e}\t{:.17e}", t.length(), section.deviations[i]);
        for param in [t.min(), t.max()] {
            let p = spatial.evaluate_point(k, param)?;
            let q = uv.evaluate_point(k, param)?;
            let r = st.evaluate_point(k, param)?;
            for value in [p.x, p.y, p.z, q.x, q.y, r.x, r.y] {
                print!("\t{value:.17e}");
            }
        }
    }
    println!();
    Ok(())
}
