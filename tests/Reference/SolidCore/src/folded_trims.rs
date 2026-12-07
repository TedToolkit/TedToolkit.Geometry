use solidcore::eval::{Curve, Curve2, Frame, Surface, folded::folded_pcurve, form, pcurve::eval_d1};
use solidcore::nurbs::{crv_basic::Curve as NurbsCurve, knots::Side, math::CPoint};
use std::error::Error;

fn xy() -> Frame {
    Frame { origin: [0., 0., 0.], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] }
}

pub fn run() -> Result<(), Box<dyn Error>> {
    let cylinder = Surface::Cylinder { frame: xy(), radius: 2. };
    let w = 0.5f64.sqrt();
    let corner = Curve::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 2., 2., 2.],
        homogeneous: vec![[2., 0., 0., 1.], [2.*w, 2.*w, 0., w], [0., 2., 0., 1.], [0., 2., 1.5, 1.], [0., 2., 3., 1.]],
    };
    observe("cylinder-corner", &cylinder, None, &corner, [0., 2.])?;
    let spatial = nurbs(&corner)?;
    let mut corner_jets = Vec::new();
    for side in [Side::Right, Side::Left] {
        corner_jets.extend(spatial.derivs(1., side, 3)?.into_iter().flat_map(|p| p.to_array()));
    }
    print_samples("corner-jets", &corner_jets);
    let wrong = Surface::Cylinder { frame: xy(), radius: 2.03 };
    observe("off-support", &wrong, None, &corner, [0., 2.])?;
    let ruling = Curve::Spline { knots: vec![0., 0., 2., 2.], points: vec![[0., 2., 0.], [0., 2., 3.]] };
    observe("polynomial-ruling", &cylinder, None, &ruling, [0., 2.])?;

    let cone = Surface::Cone { frame: xy(), radius_at_origin: 2., half_angle: 0.2f64.atan() };
    let (support, _) = form::surface(&cone, [[2.6, 5.], [0., 4.]]).ok_or("cone form")?;
    let path = conic_ramp(2.7, 4.8, 2., 0.2, [1., 3.]);
    observe("cone-quarter-form", &cone, Some(&support), &path, [0.15, 0.85])?;
    let spatial = nurbs(&path)?;
    let mut cone_stations = Vec::new();
    for i in 0..=8 {
        let t = 0.15 + 0.7 * f64::from(i) / 8.;
        cone_stations.push(t);
        cone_stations.extend(spatial.derivs(t, Side::Left, 1)?.into_iter().flat_map(|p| p.to_array()));
    }
    print_samples("cone-curve", &cone_stations);

    let (support, _) = form::surface(&cylinder, [[-0.05, 0.7], [0., 4.]]).ok_or("cylinder form")?;
    let near = conic_ramp(-2e-12, 0.6, 2., 0., [1., 1.]);
    observe("near-quarter", &cylinder, Some(&support), &near, [0., 1.])
}

fn nurbs(curve: &Curve) -> Result<NurbsCurve, Box<dyn Error>> {
    let Curve::RationalSpline { knots, homogeneous } = curve else {
        return Err("expected a rational spline".into());
    };
    let controls = homogeneous.iter().map(|&[x, y, z, w]| CPoint::new(x, y, z, w)).collect();
    Ok(NurbsCurve::new(controls, (knots.len() - homogeneous.len() - 1).try_into()?, knots.clone())?)
}

fn print_samples(name: &str, samples: &[f64]) {
    print!("{name}");
    for sample in samples {
        print!("\t{sample:.17e}");
    }
    println!();
}

fn conic_ramp(start: f64, end: f64, radius: f64, slope: f64, height: [f64; 2]) -> Curve {
    let w = ((end - start) / 2.).cos();
    let mid = (start + end) / 2.;
    let conic = [[start.cos(), start.sin(), 1.], [mid.cos(), mid.sin(), w], [end.cos(), end.sin(), 1.]];
    let mut controls = vec![[0.; 4]; 4];
    for (i, h) in controls.iter_mut().enumerate() {
        for (end, z) in height.into_iter().enumerate() {
            if i < end || i - end >= conic.len() {
                continue;
            }
            let [x, y, w] = conic[i-end];
            let coefficient = if end == 0 { (3-i) as f64 / 3. } else { i as f64 / 3. };
            let r = radius + slope * z;
            h[0] += x * r * coefficient;
            h[1] += y * r * coefficient;
            h[2] += w * z * coefficient;
            h[3] += w * coefficient;
        }
    }
    Curve::RationalSpline { knots: vec![0., 0., 0., 0., 1., 1., 1., 1.], homogeneous: controls }
}

fn observe(name: &str, label: &Surface, form: Option<&Surface>, source: &Curve,
    [a, b]: [f64; 2]) -> Result<(), Box<dyn Error>> {
    print!("{name}");
    if let Some(curve @ Curve2::Spline { .. }) = folded_pcurve(label, form, source, [a, b]) {
        let Curve2::Spline { knots, points } = &curve else { unreachable!() };
        let degree = knots.len() - points.len() - 1;
        let min_span = knots.windows(2).map(|w| w[1]-w[0]).filter(|h| *h > 0.).fold(f64::INFINITY, f64::min);
        print!("\t1\t{degree}\t{min_span:.17e}");
        for f in [0., 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.] {
            let t = if f == 1. { b } else { a + (b - a) * f };
            let ([u, v], [du, dv]) = eval_d1(&curve, t).ok_or("folded UV evaluation")?;
            print!("\t{t:.17e}\t{u:.17e}\t{v:.17e}\t{du:.17e}\t{dv:.17e}");
        }
    } else {
        print!("\t0");
    }
    println!();
    Ok(())
}
