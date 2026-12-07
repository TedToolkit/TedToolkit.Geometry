use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
use solidcore::eval::{Frame, Surface, SurfaceEval};

use super::row;

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let frame = || Frame { origin: [3., -5., 7.], x_axis: [0., 1., 0.], y_axis: [-1., 0., 0.] };
    let torus = |major_radius, minor_radius, tube_start| Surface::Torus {
        frame: frame(), major_radius, minor_radius, tube_start,
    };
    let half_angle = FRAC_PI_4;
    let apex = -1. / half_angle.tan();
    let angle = (0.5_f64).acos();
    let tiny = f64::from_bits(1);
    let cases: &[(&str, Surface, &[(f64, f64)])] = &[
        ("plane", Surface::Plane { origin: [0.; 3], u_axis: [2., 0., 0.], v_axis: [1., 3., 0.] },
            &[(2., 0.), (-100., 50.)]),
        ("cylinder", Surface::Cylinder { frame: frame(), radius: 0.05 }, &[(2., 0.), (-5., 0.1), (5., 1.)]),
        ("cone", Surface::Cone { frame: frame(), radius_at_origin: 1., half_angle },
            &[(apex, 0.), (apex + 1e-4, 0.), (apex + 1e-4, 2.1e-4), (apex - 1e-4, 2.1e-4), (10., 1.)]),
        ("tiny-cone", Surface::Cone { frame: frame(), radius_at_origin: 0., half_angle },
            &[(0., 0.), (2. * tiny, 3. * tiny), (2. * tiny, 4. * tiny)]),
        ("sphere", Surface::Sphere { frame: frame(), radius: 2. },
            &[(FRAC_PI_2, 0.), (-FRAC_PI_2, 0.), (FRAC_PI_2 - 1e-3, 0.), (FRAC_PI_2 - 1e-3, 0.005), (0., 5.)]),
        ("small-sphere", Surface::Sphere { frame: frame(), radius: 0.05 },
            &[(FRAC_PI_2, 1.), (FRAC_PI_2 - 1e-3, 1.), (FRAC_PI_2 - 1e-3, 0.01), (0., 1.)]),
        ("ring", torus(4., 3., 0.4), &[(PI - 0.4, 0.), (PI - 0.4, 1.), (PI - 0.4, 2.01), (PI - 0.4, 14.01)]),
        ("horn", torus(2., 2., 0.4), &[(PI - 0.4, 0.), (PI - 0.399, 0.), (PI - 0.399, 0.001)]),
        ("spindle", torus(1., 2., -angle), &[(PI, 0.), (PI + 1e-4, 0.001), (0., 0.001)]),
        ("collapsed-tube", torus(2., 0., 0.), &[(PI, 0.), (0., 5.)]),
        ("collapsed-sphere", Surface::Sphere { frame: frame(), radius: 0. }, &[(0., 0.), (FRAC_PI_2, 2.)]),
    ];
    for (key, surface, samples) in cases {
        let eval = SurfaceEval::new(surface)?;
        let mut values = Vec::new();
        for &(v, reach) in *samples {
            let u = -3.7;
            let [a, b] = eval.pole_within([u, v], reach)?;
            values.extend([u, v, reach, f64::from(a) + 2. * f64::from(b)]);
        }
        row(key, values);
    }
    let bad = SurfaceEval::new(&Surface::Cone { frame: frame(), radius_at_origin: 1., half_angle: 1.4 })?;
    row("refusals", [(f64::NAN, 0.), (0., -1.), (0., f64::INFINITY), (f64::MAX, 0.)]
        .into_iter().map(|(v, reach)| f64::from(bad.pole_within([0., v], reach).is_err())).collect());
    Ok(())
}

