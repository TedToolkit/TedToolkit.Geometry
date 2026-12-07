// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::eval::{EvalSurface, SurfaceEval, uv};
use solidcore::geom::spline_space::{Space, embed};
use solidcore_ops::form_fill::quad_cap::{CapSupport, Piece, construct, support};
use solidcore_ops::form_fill::regularity::certify;

type Sides = [Vec<Curve>; 4];

struct Curve {
    range: [f64; 2],
    degree: usize,
    knots: Vec<f64>,
    controls: Vec<[f64; 4]>,
}

fn bezier<const N: usize>(controls: [[f64; 4]; N]) -> Curve {
    Curve { range: [0., 1.], degree: N - 1, knots: polynomial_knots(N - 1), controls: controls.to_vec() }
}

fn polynomial_knots(degree: usize) -> Vec<f64> {
    std::iter::repeat_n(0., degree + 1).chain(std::iter::repeat_n(1., degree + 1)).collect()
}

fn line(a: [f64; 3], b: [f64; 3]) -> Curve {
    bezier([a, b].map(|[x, y, z]| [x, y, z, 1.]))
}

fn square() -> Sides {
    let corners = [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]];
    std::array::from_fn(|i| vec![line(corners[i], corners[(i + 1) % 4])])
}

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}

fn cap(key: &str, sides: &Sides) {
    let view: [Vec<_>; 4] = sides.each_ref().map(|side| side.iter().map(|c| Piece {
        range: c.range, degree: c.degree, knots: &c.knots, controls: &c.controls,
    }).collect());
    let view = view.each_ref().map(Vec::as_slice);
    let (kind, tensor) = match support(view) {
        Ok(CapSupport::Tensor(tensor)) => (1., Some(tensor)),
        Ok(CapSupport::PlanarRim(tensor)) => (2., Some(tensor)),
        Err(_) => (0., None),
    };
    row(key, [kind, f64::from(construct(view).is_ok())]);
    if let Some(tensor) = tensor {
        let [p, q] = tensor.degree;
        let size = [tensor.knots[0].len() - p - 1, tensor.knots[1].len() - q - 1];
        row(&format!("{key}-shape"), [p as f64, q as f64, size[0] as f64, size[1] as f64]
            .into_iter().chain(tensor.knots.iter().flatten().copied()));
        row(&format!("{key}-controls"), tensor.controls.iter().flatten().copied());
        let surface = EvalSurface::nurbs(tensor.degree, tensor.knots, size, tensor.controls);
        let domain = uv::domain(&surface);
        let surface = SurfaceEval::Eval(surface, domain);
        row(&format!("{key}-jets"), [[0., 0.], [0.1875, 0.2], [0.375, 0.5], [0.77, 0.8], [1., 1.]]
            .into_iter().flat_map(|[u, v]| {
                let (point, du, dv) = surface.derivs(u, v).unwrap();
                [point, du, dv].into_iter().flat_map(|p| p.to_array())
            }));
    }
}

fn tangent(h: f64) -> Sides {
    let a = [0., 0., 0., 1.];
    let b = [1., 0., 0., 1.];
    let c = [2., 2., 0., 1.];
    let d = [1., 1., 0., 1.];
    [vec![bezier([a, b])], vec![bezier([b, [1.5, 0.5, 0., 1.], c])],
     vec![bezier([c, d])], vec![bezier([d, [0.5, h, 0., 1.], a])]]
}

fn rotate(side: &mut [[f64; 4]]) {
    for [x, y, ..] in side { (*x, *y) = (-*y, *x); }
}

fn planar_fallback() -> Sides {
    let mut side = [[1., 0., 0., 1.], [1., 0.5, 0., 1.], [0.5, 1.015625, 0., 1.], [0., 1., 0., 1.]];
    std::array::from_fn(|_| {
        let result = vec![bezier(side)];
        rotate(&mut side);
        result
    })
}

fn split_cylinder() -> Sides {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let arc = [[1., 0., 0., 1.], [w, w, 0., w], [0., 1., 0., 1.]];
    let base = Space::polynomial(2, 0., 1.).unwrap();
    let split = Space::new(2, vec![0., 0., 0., 0.375, 0.375, 1., 1., 1.]).unwrap();
    let split = embed(&base, &arc, &split).unwrap();
    let top = |range, controls: &[[f64; 4]], scale| Curve {
        range, degree: 2, knots: polynomial_knots(2),
        controls: controls.iter().rev().map(|&[x, y, _, w]| [x * scale, y * scale, (2. * w) * scale, w * scale]).collect(),
    };
    [vec![bezier(arc.map(|p| p.map(|x| 7. * x)))],
     vec![bezier(std::array::from_fn::<_, 4, _>(|j| [0., 1., 2. * j as f64 / 3., 1.]))],
     vec![top([0., 0.625], &split[2..], 3.), top([0.625, 1.], &split[..3], 11.)],
     vec![line([1., 0., 2.], [1., 0., 0.])]]
}

fn rounded(split: bool) -> Sides {
    let bottom = [[-1., -1., 0., 1.], [-0.75, -1.25, 0., 1.], [0.75, -1.25, 0., 1.], [1., -1., 0., 1.]];
    let cubic = Space::polynomial(3, 0., 1.).unwrap();
    let quartic = Space::polynomial(4, 0., 1.).unwrap();
    let half = Space::new(4, vec![0., 0., 0., 0., 0., 0.5, 0.5, 0.5, 0.5, 1., 1., 1., 1., 1.]).unwrap();
    let mut side = embed(&cubic, &bottom, &quartic).unwrap();
    std::array::from_fn(|i| {
        let mut controls = side.clone();
        if i == 0 { controls[2][2] = 0.0625; }
        rotate(&mut side);
        if split {
            let controls = embed(&quartic, &controls, &half).unwrap();
            vec![Curve { range: [0., 0.5], degree: 4, knots: polynomial_knots(4), controls: controls[..5].to_vec() },
                 Curve { range: [0.5, 1.], degree: 4, knots: polynomial_knots(4), controls: controls[4..].to_vec() }]
        } else {
            vec![Curve { range: [0., 1.], degree: 4, knots: polynomial_knots(4), controls }]
        }
    })
}

fn regularity() {
    let unit = polynomial_knots(1);
    let quadratic = polynomial_knots(2);
    let seam = [0., 0., 0.5, 1., 1.];
    let collapsed = [[0., 0., 0., 1.], [1., 0., 0., 1.], [0., 0., 0., 1.], [1., 1., 0., 1.]];
    let reversing: Vec<_> = [0., 1.].into_iter().flat_map(|v| [0., 1., 0.].map(|u| [u, v, 0., 1.])).collect();
    let e = 2f64.powi(-40);
    let turn: Vec<_> = (0..3).flat_map(|j| (0..2).map(move |i| {
        let (u, v) = (f64::from(i), f64::from(j) / 2.);
        let s = [u + v, u * v + if j == 2 { 1. } else { 0. } - e * v, u + v + e * v];
        let [x, y, z] = [[2., 3., 6.], [3., -6., 2.], [6., 2., -3.]].map(|r| r[0] * s[0] + r[1] * s[1] + r[2] * s[2]);
        [x, y, z, 1.]
    })).collect();
    let mut breaks = (0..=16).map(|i| f64::from(i) / 16.).collect::<Vec<_>>();
    breaks.extend((0..=16).map(|i| { let t = f64::from(i) / 16.; 1. - t * t }));
    breaks.sort_by(f64::total_cmp);
    breaks.dedup();
    let knots: Vec<_> = std::iter::once(0.).chain(breaks.iter().copied()).chain(std::iter::once(1.)).collect();
    let grid: Vec<_> = breaks.iter().flat_map(|&v| breaks.iter().map(move |&u| [u, v, 0., 1.])).collect();
    row("regularity", [
        certify([1, 1], [&unit, &unit], [2, 2], &collapsed).unwrap(),
        certify([1, 1], [&seam, &unit], [3, 2], &reversing).unwrap(),
        certify([1, 2], [&unit, &quadratic], [2, 3], &turn).unwrap(),
        certify([1, 1], [&knots, &knots], [29, 29], &grid).unwrap(),
    ].map(f64::from));
    let mut nonpositive = collapsed;
    nonpositive[0][3] = 0.;
    row("regularity-record-refusals", [
        certify([1, 1], [&unit, &unit], [2, 2], &nonpositive).is_err(),
        certify([1, 1], [&unit, &unit], [2, 2], &collapsed[..3]).is_err(),
    ].map(f64::from));
}

fn refusals() {
    let mut pieces = square();
    pieces[0][0].range = [0.125, 1.];
    cap("missing-start", &pieces);
    pieces[0][0].range = [0., 0.75];
    cap("incomplete", &pieces);
    pieces[0][0].range = [0., 1.];
    pieces[0][0].knots[2..].fill(2.);
    cap("nonunit-curve", &pieces);
    let mut pieces = square();
    pieces[0][0].controls[1][3] = -1.;
    cap("negative-weight", &pieces);
    let mut pieces = square();
    pieces.swap(1, 3);
    cap("out-of-order", &pieces);
    let mut pieces = square();
    pieces[3][0].controls[1][3] = 2.;
    cap("weight-closure", &pieces);
    let mut pieces = square();
    pieces[0] = vec![
        Curve { range: [0., 0.5], degree: 1, knots: vec![0., 0., 0.5, 1., 1.],
            controls: vec![[0., 0., 0., 1.], [0.25, 0., 0., 1.], [0.5, 0., 0., 1.]] },
        Curve { range: [0.5, 1.], ..bezier([[0.5, 0., 0., 1.], [0.75, 0., 0., 1.], [1., 0., 0., 1.]]) },
    ];
    cap("within-side-degree", &pieces);
    pieces[0] = vec![
        Curve { range: [0., 0.5], ..line([0., 0., 0.], [0.5, 0., 0.]) },
        Curve { range: [0.5, 1.], ..line([0.5, 0., 0.], [1., 0., 0.]) },
    ];
    pieces[2] = vec![bezier([[1., 1., 0., 1.], [0.5, 1., 0., 1.], [0., 1., 0., 1.]])];
    cap("opposite-side-degree", &pieces);
}

fn main() {
    cap("square", &square());
    cap("tangent", &tangent(0.));
    cap("crossing", &tangent(-2f64.powi(-40)));
    cap("planar-rim", &planar_fallback());
    cap("split-cylinder", &split_cylinder());
    cap("rounded", &rounded(false));
    cap("rounded-split", &rounded(true));
    type InputPiece = ([f64; 2], usize, Vec<f64>, Vec<[f64; 4]>);
    // The upstream 64 mm retained Form rim is shared with the managed regression.
    let retained: [Vec<InputPiece>; 4] = serde_json::from_str(include_str!("../../quad_cap_rounded_rim.input.json")).unwrap();
    let retained = retained.map(|side| side.into_iter().map(|(range, degree, knots, controls)|
        Curve { range, degree, knots, controls }).collect());
    cap("retained-rim", &retained);
    regularity();
    refusals();
}
