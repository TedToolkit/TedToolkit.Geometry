// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Vec3, eval::{Frame, Surface, SurfaceEval}, geom::form_fill::linkage::surface_jet};
use solidcore_ops::form_fill::linkage::{Jet, from_partials};

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn main() {
    geometry();
    targets();
    refusals();
}

fn frame() -> Frame {
    Frame { origin: [1., -2., 0.5], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] }
}

fn geometry() {
    let sphere = Surface::Sphere { frame: frame(), radius: 7. };
    let cylinder = Surface::Cylinder { frame: frame(), radius: 4. };
    observe("sphere2", &sphere, [0.3, 0.2], 2, false);
    observe("sphere4", &sphere, [2., -0.9], 4, false);
    observe("sphere-flipped", &sphere, [4.5, 1.1], 4, true);
    observe("cylinder", &cylinder, [0.7, 3.], 4, false);
    observe("cone", &Surface::Cone { frame: frame(), radius_at_origin: 3., half_angle: 0.31 }, [0.6, 1.1], 4, false);
    observe("torus", &Surface::Torus { frame: frame(), major_radius: 6., minor_radius: 2., tube_start: -0.18 },
        [0.8, 0.9], 4, false);
    observe("plane", &Surface::Plane { origin: [3., -1., 7.], u_axis: [2., 0., 0.], v_axis: [0.5, 3., 0.] },
        [0.4, -0.3], 4, false);
    let data = (0..=2).map(|i| (0..=2).map(|j| {
        let x = f64::from(i);
        let y = f64::from(j);
        let z = 0.3 * x * y + 0.08 * x * x + 0.23 * y * y;
        let w = 1. + 0.17 * f64::from((i + 2 * j) % 3);
        [x * w, y * w, z * w, w]
    }).collect()).collect();
    observe("rational-graph", &Surface::RationalSpline { u_knots: vec![0., 0., 0., 1., 1., 1.],
        v_knots: vec![-1., -1., -1., 2., 2., 2.], homogeneous: data }, [0.44, 0.6], 4, false);

    let w = std::f64::consts::FRAC_1_SQRT_2;
    let weights = [[5., -2., 0.5, 1.], [5. * w, 2. * w, 0.5 * w, w], [1., 2., 0.5, 1.]];
    let data = weights.map(|h| vec![h, [h[0], h[1], h[2] + 3. * h[3], h[3]]]).to_vec();
    let spline = Surface::RationalSpline { u_knots: vec![0., 0., 0., 1., 1., 1.], v_knots: vec![0., 0., 3., 3.], homogeneous: data };
    observe("rational-cylinder", &spline, [0.46, 1.7], 4, false);
}

fn observe(key: &str, surface: &Surface, uv: [f64; 2], order: usize, flip: bool) {
    let s = SurfaceEval::new(surface).unwrap();
    let (_, su, sv) = s.derivs(uv[0], uv[1]).unwrap();
    let cross = su.cross(sv);
    let n = cross / cross.dot(cross).sqrt() * if flip { -1. } else { 1. };
    let along = su / su.dot(su).sqrt() + sv / sv.dot(sv).sqrt() * 0.37;
    let w = along / along.dot(along).sqrt();
    let native = surface_jet(&s, uv, n, w, order).unwrap();
    let partials = s.partials(uv[0], uv[1]).unwrap().map(|r| r.map(|v| v.to_array().into()));
    let portable = from_partials(&partials, n.to_array().into(), w.to_array().into(), order).unwrap();
    assert_eq!(portable.forms, native.forms);
    row(key, uv.into_iter().chain([order as f64]).chain(n.to_array()).chain(w.to_array())
        .chain((2..=order).flat_map(|m| native.forms[m - 2].into_iter().take(m + 1))));
    let a = [0.6, -0.8];
    row(&format!("{key}-direction"), (2..=order).map(|m| portable.form(m, a).unwrap()));
}

fn targets() {
    let forms = [[2., 0.5, -1., 0., 0.], [0.3, -0.2, 0.1, 0.7, 0.], [1.2, -0.4, 0.6, -1.3, 0.9]];
    let derivatives = [[0.8, 0.4], [0.1, -0.5], [-0.3, 0.6]];
    for order in 2..=4 {
        let jet = Jet { order, forms };
        let rows = jet.linearised(&derivatives).unwrap();
        row(&format!("targets-{order}"), rows.into_iter().flat_map(|t| [t.value].into_iter().chain(t.gradient.into_iter().flatten())));
        row(&format!("values-{order}"), jet.targets(&derivatives).unwrap());
    }
}

fn refusals() {
    let sphere = SurfaceEval::new(&Surface::Sphere { frame: frame(), radius: 2. }).unwrap();
    let jet = Jet { order: 3, forms: [[0.; 5]; 3] };
    row("refusals", [
        surface_jet(&sphere, [0., 0.], Vec3::X, Vec3::Y, 1).is_none(),
        surface_jet(&sphere, [0., 0.], Vec3::X, Vec3::Y, 5).is_none(),
        surface_jet(&sphere, [0., std::f64::consts::FRAC_PI_2], Vec3::Z, Vec3::X, 2).is_none(),
        surface_jet(&sphere, [f64::NAN, 0.], Vec3::X, Vec3::Y, 2).is_none(),
        jet.form(4, [0., 1.]).is_none(),
        jet.targets(&[[0.5, 0.4]]).is_none(),
        !Jet { order: 2, forms: [[f64::NAN; 5]; 3] }.is_finite(),
    ].map(f64::from));
}
