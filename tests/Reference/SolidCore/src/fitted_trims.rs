use solidcore::{Vec3, eval::{Frame, Surface, SurfaceEval, form, pcurve}};
use solidcore_ops::pcurve::{TrimFace, Trims};
use solidcore_record::brep::{Curve, Curve2, Frame as RecordFrame, Loop, Surface as RecordSurface};
use solidcore_step::assembly::{Assembly, Bound, Kind};
use std::{cell::Cell, error::Error};

const ORIGIN: [f64; 3] = [0., 0., 0.];
const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];

pub fn run() -> Result<(), Box<dyn Error>> {
    let cylinder = Surface::Cylinder { frame: Frame { origin: ORIGIN, x_axis: X, y_axis: Y }, radius: 2. };
    project("inclined-cylinder", &cylinder, [2.8, 3.6], |t| {
        Vec3::new(2. * t.cos(), 2. * t.sin(), 1. + t.cos())
    }, |t| [t, 1.])?;

    let patch = Surface::Spline {
        u_knots: vec![0., 0., 1., 1.],
        v_knots: vec![0., 0., 1., 1.],
        points: vec![vec![ORIGIN, Y], vec![X, [1., 1., 0.25]]],
    };
    project("patch-guide", &patch, [-0.75, 2.25], |t| {
        let s = (t + 0.75) / 3.;
        let (u, v) = (0.1 + 0.8 * s, 0.3 + 1.2 * s * (1. - s));
        Vec3::new(u, v, 0.25 * u * v)
    }, |_| [0.5, 0.5])?;

    let folded = Surface::Spline {
        u_knots: vec![0., 0., 0., 1., 1., 1.],
        v_knots: vec![0., 0., 1., 1.],
        points: [1., -1., 1.].map(|x| vec![[x, 0., 0.], [x, 1., 0.25 * x]]).to_vec(),
    };
    let guide = |s: f64| {
        let x = (0.4 + 0.4 * s).powi(2);
        let y = 0.3 + 0.8 * s * (1. - s);
        Vec3::new(x, y, 0.25 * x * y)
    };
    project("folded-left", &folded, [0., 1.], guide, |_| [0.2, 0.5])?;
    project("folded-right", &folded, [0., 1.], guide, |_| [0.8, 0.5])?;

    let sphere = Surface::Sphere { frame: Frame { origin: ORIGIN, x_axis: X, y_axis: Y }, radius: 1. };
    project("pole-incidence", &sphere, [0., 1.8], |t| {
        let radial = 0.5 * (1. - t.cos());
        Vec3::new(radial, 0.5f64.sqrt() * t.sin(), 1. - radial)
    }, |_| [std::f64::consts::FRAC_PI_2, 0.])?;
    quarter_fit()
}

fn project(name: &str, surface: &Surface, [lo, hi]: [f64; 2], point: impl Fn(f64) -> Vec3,
    seed: impl Fn(f64) -> [f64; 2]) -> Result<(), Box<dyn Error>> {
    let eval = SurfaceEval::new(surface)?;
    print!("{name}");
    for i in 0..=32 {
        let t = if i == 32 { hi } else { lo + (hi - lo) * i as f64 / 32. };
        let near = seed(t);
        let [mut u, v] = eval.project(point(t), Some(near), 1e-7).ok_or("point projection")?;
        if let Some(period) = eval.domain().period[0] {
            u += ((near[0] - u) / period).round() * period;
        }
        print!("\t{t:.17e}\t{u:.17e}\t{v:.17e}");
    }
    println!();
    Ok(())
}

// Replays the endpoint provider from SolidCore's projected quarter-line regression.
#[derive(Default)]
struct Projected {
    fitted: Cell<usize>,
    authored: Cell<usize>,
}

impl Trims for Projected {
    fn trims(&self, face: &TrimFace<'_>) -> Result<Vec<Vec<Curve2>>, String> {
        let RecordSurface::Cylinder { frame, .. } = face.surface else { return Err("expected cylinder".into()); };
        let vector = |[x, y, z]: [f64; 3]| Vec3::new(x, y, z);
        let (o, x, y) = (vector(frame.origin), vector(frame.x_axis), vector(frame.y_axis));
        let z = x.cross(y);
        let center = (face.domain[0][0] + face.domain[0][1]) / 2.;
        let at = |point: [f64; 3]| {
            let d = vector(point) - o;
            let angle = d.dot(y).atan2(d.dot(x));
            let u = form::param(angle);
            [u + 4. * ((center - u) / 4.).round(), d.dot(z)]
        };
        let mut loops = Vec::new();
        for boundary in &face.loops {
            let mut curves = Vec::new();
            for usage in boundary {
                if let Some(curve) = &usage.pcurve {
                    self.authored.set(self.authored.get() + 1);
                    curves.push(curve.clone());
                } else {
                    self.fitted.set(self.fitted.get() + 1);
                    let edge = &face.edges[usage.edge as usize];
                    let [a, b] = edge.interval;
                    curves.push(Curve2::Spline { knots: vec![a, a, b, b],
                        points: edge.vertices.map(|i| at(face.vertices[i as usize])).to_vec() });
                }
            }
            loops.push(curves);
        }
        Ok(loops)
    }
}

fn quarter_fit() -> Result<(), Box<dyn Error>> {
    let radius = 0.2;
    let eps: f64 = 1.9e-3 / radius;
    let height = 5.;
    let end = 100f64.to_radians();
    let provider = Projected::default();
    let mut assembly = Assembly::new(2e-3, Some(&provider));
    let at = |u: f64, z, r| [r * u.cos(), r * u.sin(), z];
    let corners = [at(-eps, 0., radius + 6e-4), at(end, 0., radius),
        at(end, height, radius), at(eps, height, radius + 6e-4)];
    let vertices = corners.map(|p| assembly.add_vertex(p).unwrap());
    let frame = |z| RecordFrame { origin: [0., 0., z], x_axis: X, y_axis: Y };
    let low = assembly.add_edge(10, Curve::Circle { frame: frame(0.), radius }, [-eps, end], [vertices[0], vertices[1]])?;
    let high = assembly.add_edge(11, Curve::Circle { frame: frame(height), radius }, [eps, end], [vertices[3], vertices[2]])?;
    let right = assembly.add_edge(12, Curve::Line { start: corners[1], end: corners[2] }, [0., 1.], [vertices[1], vertices[2]])?;
    let left = assembly.add_edge(13, Curve::Line { start: corners[0], end: corners[3] }, [0., 1.], [vertices[0], vertices[3]])?;
    let face = assembly.add_face(14, RecordSurface::Cylinder { frame: frame(0.), radius },
        vec![Bound::Edges(vec![low, right, (high.0, !high.1), (left.0, !left.1)])], Some(0), true)?;
    let result = assembly.finish(15, "projected quarter line".into(), vec![vec![(face, true)]], Kind::Model)?;
    let face = &result.brep.faces[0];
    let Loop::Edges { edges } = &face.loops[0] else { return Err("expected boundary".into()); };
    let to_eval = |curve: &Curve2| match curve {
        Curve2::Spline { knots, points } => solidcore::eval::Curve2::Spline { knots: knots.clone(), points: points.clone() },
        Curve2::RationalSpline { knots, homogeneous } =>
            solidcore::eval::Curve2::RationalSpline { knots: knots.clone(), homogeneous: homogeneous.clone() },
    };
    let mut candidates = edges.iter().filter(|edge| {
        matches!(result.brep.edges[edge.edge as usize].curve, Curve::Line { .. })
    }).map(|edge| to_eval(&edge.pcurve)).collect::<Vec<_>>();
    candidates.sort_by(|a, b| pcurve::eval(a, 0.).unwrap()[0].total_cmp(&pcurve::eval(b, 0.).unwrap()[0]));
    let skew = &candidates[0];
    let [u0, v0] = pcurve::eval(skew, 0.).ok_or("skew start")?;
    let [u1, v1] = pcurve::eval(skew, 1.).ok_or("skew end")?;
    println!("quarter-fit\t{}\t{}\t{:.17e}\t{u0:.17e}\t{v0:.17e}\t{u1:.17e}\t{v1:.17e}",
        provider.fitted.get(), provider.authored.get(), face.domain[0][0]);
    Ok(())
}
