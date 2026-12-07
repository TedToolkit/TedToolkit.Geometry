// Observations from the pinned convexity certificate.
use super::{Net, Tensor};
use super::certify::{AffinePatch, affine_fundamentals, affine_net, certified_convex, fundamentals, net_surface,
    sides_on_planes, t_mul_fast, t_nonneg, t_pieces};
use solidcore::blend::blend_setback::Face;
use solidcore::math::{Point2, Point3, Vec3};
use solidcore::surface::surface::Surface;
use solidcore::Kernel;
use std::error::Error;

pub(crate) fn run() -> std::result::Result<(), Box<dyn Error>> {
    let mut rng = Lcg(1557);
    for (i, (p, q, r, s)) in [(0, 0, 0, 0), (0, 3, 2, 0), (1, 1, 9, 9), (3, 9, 12, 27), (9, 9, 9, 9), (2, 5, 0, 7)]
        .into_iter().enumerate()
    {
        let a = rng.tensor(p, q);
        let b = rng.tensor(r, s);
        emit_tensor(&format!("product-{i}"), &t_mul_fast(&a, &b)?, 1);
    }

    let mut rng = Lcg(14460);
    let patch = rational_patch(&mut rng);
    let axis = Vec3::new(0.3, -0.2, 1.0);
    let affine = affine_fundamentals(&patch, axis)?;
    emit_tensor("orientation", &affine.o, 17);
    for (k, (base, terms)) in affine.q0.iter().zip(&affine.qj).enumerate() {
        emit_tensor(&format!("base-{k}"), base, 17);
        for (j, term) in terms.iter().enumerate() {
            emit_tensor(&format!("term-{k}-{j}"), term, 17);
        }
    }
    let moved = affine_net(&patch, &[1., 0.11, 2., 0., 3., -0.07, 4., 0.05, 5., -0.2], axis)?;
    let evaluated = fundamentals(&moved, axis)?;
    for (i, term) in evaluated.iter().enumerate() {
        emit_tensor(&format!("evaluated-{i}"), term, 17);
    }
    let surface = Surface::from(net_surface(&moved)?);
    let mut xyz = Vec::new();
    for (u, v) in [(0., 0.), (0.23, 0.71), (0.7, 0.6), (1., 1.)] {
        let p = surface.evaluate_point(&Kernel::default(), Point2::new(u, v))?;
        xyz.extend([p.x, p.y, p.z]);
    }
    emit("surface", &xyz);

    let (plus, minus) = (sign_tensor(0.25), sign_tensor(0.21));
    emit("subdivision", &[t_nonneg(&plus, 0., 0)? as f64, t_nonneg(&plus, 0., 1)? as f64,
        t_nonneg(&minus, 0., 0)? as f64, t_nonneg(&minus, 0., 1)? as f64]);
    let pieces = t_pieces(&Tensor { p: 2, q: 1, c: vec![0., 2., -1., 3., 8., 0.5] }, 2)?;
    let piece_values: Vec<_> = pieces.into_iter().flat_map(|piece| piece.c).collect();
    emit("piece-order", &piece_values);
    let planes = [Face::plane(Point3::ZERO, Vec3::Z)];
    let graphs = [graph("bowl"), graph("reversed"), graph("seamed"), graph("saddle"), graph("twist"), graph("fold")];
    for (kind, net) in ["bowl", "reversed", "seamed", "saddle", "twist", "fold"].into_iter().zip(&graphs) {
        let nets = std::slice::from_ref(net);
        let seams = sides_on_planes(nets, 1, &planes, &[0]);
        let first = certified_convex(nets, &seams, Vec3::Z, 6)?.err().map_or(-1., |i| i as f64);
        emit(kind, &[u8::from(seams[0]) as f64, u8::from(seams[1]) as f64, first]);
    }
    let first = certified_convex(&graphs, &[], Vec3::Z, 6)?.err().map_or(-1., |i| i as f64);
    emit("first-failure", &[first]);
    Ok(())
}

fn emit_tensor(name: &str, tensor: &Tensor, stride: usize) {
    let mut values = vec![tensor.p as f64, tensor.q as f64];
    values.extend(tensor.c.iter().step_by(stride));
    if (tensor.c.len() - 1) % stride != 0 {
        values.push(*tensor.c.last().unwrap());
    }
    emit(name, &values);
}

fn emit(name: &str, values: &[f64]) {
    print!("{name}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn sign_tensor(s: f64) -> Tensor {
    let middle = s - 0.5;
    Tensor { p: 2, q: 1, c: vec![s, s, middle, middle, s, s] }
}

fn graph(kind: &str) -> Net {
    let mut pts = Vec::new();
    for i in 0..=2 {
        for j in 0..=2 {
            let u = i as f64 / 2.;
            let v = j as f64 / 2.;
            let u2 = f64::from(u8::from(i == 2));
            let v2 = f64::from(u8::from(j == 2));
            let (x, z) = match kind {
                "bowl" => (u, u2 + v2),
                "reversed" => (1. - u, f64::from(u8::from(i == 0)) + v2),
                "seamed" => (u, v2 * (1. + 0.2 * u2)),
                "saddle" => (u, u2 - v2),
                "twist" => (u, u * v),
                "fold" => (if i == 1 { -1. } else { 1. }, u),
                _ => unreachable!(),
            };
            pts.push([x, v, z, 1.]);
        }
    }
    Net { p: 2, q: 2, pts }
}

// Input sequence from the pinned product and rational-affine unit tests.
struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        let x = (self.0 >> 11) as f64 / (1u64 << 53) as f64 * 2. - 1.;
        match self.0 % 11 {
            0 => 0.,
            1 => -0.,
            _ => x,
        }
    }

    fn tensor(&mut self, p: usize, q: usize) -> Tensor {
        Tensor { p, q, c: (0..(p + 1) * (q + 1)).map(|_| self.next()).collect() }
    }
}

fn rational_patch(rng: &mut Lcg) -> AffinePatch {
    let (p, q) = (3, 7);
    let mut pts = Vec::new();
    for i in 0..=p {
        for j in 0..=q {
            let w = 1. + 0.5 * rng.next();
            let x = i as f64 + 0.1 * rng.next();
            let y = j as f64 + 0.1 * rng.next();
            let z = 0.3 * rng.next();
            pts.push([(x + 20.) * w, (y - 7.) * w, (z + 3.) * w, w]);
        }
    }
    let mut z: Vec<_> = (0..4).map(|_| rng.tensor(p, q)).collect();
    let mut single = vec![0.; pts.len()];
    single[9] = 1.;
    z.push(Tensor { p, q, c: single });
    let index = (0..z.len()).map(|i| 2 * i + 1).collect();
    AffinePatch { base: Net { p, q, pts }, index, z }
}
