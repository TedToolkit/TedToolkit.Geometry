// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the all-hit ray regressions in solidcore/src/query/brep.rs.

use solidcore_ops::body::{Body, make_box, make_cylinder, make_sphere, make_torus};
use solidcore_ops::boolean::{BooleanOp, boolean};
use solidcore_record::brep::Curve;

const X: [f64; 3] = [1., 0., 0.];
const Z: [f64; 3] = [0., 0., 1.];

fn emit(body: &Body, key: &str, origin: [f64; 3], direction: [f64; 3]) {
    let (_, order) = body.to_record().unwrap();
    let hits = body.face_hits_by_ray(&order, origin, direction).unwrap();
    print!("{key}");
    for h in hits {
        for v in h.point.into_iter().chain([h.distance, h.face as f64]) {
            print!("\t{v:.17e}");
        }
    }
    println!();
}

fn refusal(body: &Body, key: &str, origin: [f64; 3], direction: [f64; 3]) {
    let (_, order) = body.to_record().unwrap();
    let rejected = body.face_hits_by_ray(&order, origin, direction).is_err();
    println!("{key}\t{}", u8::from(rejected));
}

fn spline_tube() -> Body {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let ring = |z: f64| Curve::RationalSpline {
        knots: vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.],
        homogeneous: [(5., 0., 1.), (5., 5., w), (0., 5., 1.), (-5., 5., w),
            (-5., 0., 1.), (-5., -5., w), (0., -5., 1.), (5., -5., w), (5., 0., 1.)]
            .map(|(x, y, w)| [x * w, y * w, z * w, w]).to_vec(),
    };
    let sheet = solidcore_ops::surface::ruled(&ring(0.), &ring(10.), false).unwrap();
    Body::from_record(&sheet, false).unwrap().0
}

fn main() {
    let cube = make_box([-5., -5., -5.], [10., 10., 10.]).unwrap();
    emit(&cube, "box-through", [-20., 0., 0.], X);
    emit(&cube, "box-far-miss", [20., 0., 0.], X);
    emit(&cube, "box-overlap-face", [-20., 0., 5.], X);
    emit(&cube, "box-overlap-edge", [-20., 5., 5.], X);
    emit(&cube, "box-near-miss", [-20., 5.0005, 0.], X);
    emit(&cube, "box-vertex", [1., 1., 1.], [1., 1., 1.]);
    emit(&cube, "box-edge", [1., 1., 0.], [1., 1., 0.]);
    emit(&cube, "box-origin-out", [5., 0., 0.], X);
    emit(&cube, "box-huge-direction", [-20., 0., 0.], [1e200, 0., 0.]);
    emit(&cube, "box-small-direction", [-20., 0., 0.], [2e-12, 0., 0.]);
    refusal(&cube, "invalid-far", [-1e155, 0., 0.], X);
    refusal(&cube, "invalid-direction", [-20., 0., 0.], [1e-13, 0., 0.]);

    let tube = make_cylinder([0., 0., 0.], 5., 20.).unwrap();
    emit(&tube, "cylinder-chord", [-20., 3., 10.], X);
    emit(&tube, "cylinder-inside", [0., 3., 10.], X);
    emit(&tube, "cylinder-seam", [-20., 0., 10.], X);
    emit(&tube, "cylinder-seam-reverse", [20., 0., 10.], [-1., 0., 0.]);
    emit(&tube, "cylinder-grazing", [-20., 4.9999, 10.], X);
    emit(&tube, "cylinder-tolerance-grazing", [-20., 4.99999, 10.], X);
    emit(&tube, "cylinder-rim", [-20., 4.99999, 19.999995], X);
    emit(&tube, "cylinder-shallow-out", [0., 4.997, -20.], [0., 0.0001, 1.]);
    emit(&tube, "cylinder-shallow-in", [0., 5.0005, 5.], [0., -0.0001, 1.]);
    let thin = make_cylinder([1., 0., 0.], 4e-4, 1.).unwrap();
    emit(&thin, "cylinder-close-pair", [-19., 0., 0.5], X);

    let spline = spline_tube();
    emit(&spline, "spline-tube-chord", [-20., 3., 4.], X);
    emit(&spline, "spline-tube-seam", [-20., 0., 4.], X);
    emit(&spline, "spline-tube-trim-miss", [-20., 3., 10.1], X);

    let ball = make_sphere([0., 0., 0.], 2.).unwrap();
    emit(&ball, "sphere-poles", [0., 0., -20.], Z);
    emit(&ball, "sphere-seam", [-20., 0., 0.], X);
    emit(&ball, "sphere-grazing-seam", [1.99999, 0., -20.], Z);
    emit(&ball, "sphere-origin-off", [2.000005, 0., 0.], X);
    emit(&ball, "sphere-outside-near", [2.000005, 0., -20.], Z);
    emit(&ball, "sphere-outside-far", [2.00002, 0., -20.], Z);
    for (key, inset, turn) in [("sphere-tangent-on-seam", 0., 0.), ("sphere-tangent-oblique", 0., 0.6),
                              ("sphere-close-on-seam", 1e-7, 0.), ("sphere-close-oblique", 1e-7, 0.6)] {
        let (sin, cos) = f64::sin_cos(turn);
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let p = [cos * h * (2. - inset), sin * h * (2. - inset), h * (2. - inset)];
        let d = [-cos * h, -sin * h, h];
        emit(&ball, key, [p[0] - 20. * d[0], p[1] - 20. * d[1], p[2] - 20. * d[2]], d);
    }

    let ring = make_torus([0., 0., 0.], 10., 2.).unwrap();
    emit(&ring, "torus-four", [-20., 0., 0.], X);
    emit(&ring, "torus-inner-graze", [-20., 7.99999, 0.], X);
    let upper_ball = make_sphere([0., 0., 20.], 2.).unwrap();
    let block = make_box([-5., -5., 0.], [10., 10., 10.]).unwrap();
    let two = boolean(block, upper_ball, BooleanOp::Union).unwrap().unwrap();
    emit(&two, "disjoint-bodies", [0.6, 0.8, -5.], Z);
}
