use solidcore::eval::plan::{EvalCurve, EvalSurface, uv};

use super::row;

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let s = ring(true);
    let domain = uv::domain(&s);
    let mut values = domain.period.into_iter().map(|p| p.unwrap_or(0.)).collect::<Vec<_>>();
    for u in [1.25, -0.25, 3.6, 1. + f64::EPSILON, -1e-17] {
        values.push(s.wrap([u, 0.4])[0]);
    }
    for u in [0.25, 1.25] {
        let (p, du, dv) = s.derivs(u, 0.4).ok_or("ring witness")?;
        values.extend([p, du, dv].into_iter().flat_map(|v| [v.x, v.y, v.z]));
    }
    row("ring-zero-weight", values);

    let domain = uv::domain(&ring(false));
    let mut lifts = Vec::new();
    for (x, near) in [(0.25, 1.75), (0.75, 0.25), (0.02, 0.98), (1.125, -2.975)] {
        lifts.push(uv::unwrap(x, near, domain.period[0]));
    }
    row("ring-lifts", lifts);

    for (key, closed, swap) in [("torus-lift", true, false), ("torus-swapped-lift", true, true),
                                 ("cylinder-lift", false, false)] {
        let s = revolution(closed, swap);
        let domain = uv::domain(&s);
        let coordinates = if swap { [0.1, 0.15] } else { [0.15, 0.1] };
        let reference = if swap { [6.2, 0.95] } else { [0.95, 6.2] };
        row(key, vec![uv::unwrap(coordinates[0], reference[0], domain.period[0]),
                      uv::unwrap(coordinates[1], reference[1], domain.period[1])]);
    }
    Ok(())
}

fn ring(zero_weight: bool) -> EvalSurface {
    let knots_u = vec![0., 0., 0., 0.25, 0.5, 0.75, 1., 1., 1.];
    let mut ctrl = Vec::new();
    for z in [0., 3.] {
        let rail = [[2., 0.], [2., 2.], [-2., 2.], [-2., -2.], [2., -2.], [2., 0.]];
        for (i, [x, y]) in rail.into_iter().enumerate() {
            let weight = if i == 3 && zero_weight { 0. } else { 1. };
            ctrl.push([x * weight, y * weight, z * weight, weight]);
        }
    }
    EvalSurface::nurbs([2, 1], [knots_u, vec![0., 0., 1., 1.]], [6, 2], ctrl)
}

fn revolution(closed: bool, swap: bool) -> EvalSurface {
    let profile = if closed {
        let rail = [[4., 0.], [4., 1.], [3., 1.], [2., 1.], [2., 0.], [2., -1.], [3., -1.], [4., -1.], [4., 0.]];
        let ctrl = rail.into_iter().enumerate().map(|(i, [x, z])| {
            let w = if i % 2 == 0 { 1. } else { std::f64::consts::FRAC_1_SQRT_2 };
            [x * w, 0., z * w, w]
        }).collect();
        EvalCurve { degree: 2, knots: vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.], ctrl }
    } else {
        EvalCurve { degree: 1, knots: vec![0., 0., 1., 1.],
                    ctrl: vec![[3., 0., 0., 1.], [3., 0., 4., 1.]] }
    };
    EvalSurface::Revolved { profile, origin: [0.; 3].into(), axis: [0., 0., 1.].into(),
                           transform: [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.]], swap }
}
