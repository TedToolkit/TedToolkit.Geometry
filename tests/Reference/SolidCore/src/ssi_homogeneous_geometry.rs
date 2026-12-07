use ssi::geom3::{Frame, V3, clamp, insert_knot};
use ssi::Patch;

use super::emit;

const U: [f64; 11] = [-2., -0.5, 0.2, 0.2, 0.65, 0.65, 1.1, 1.6, 1.6, 2.7, 4.];
const V: [f64; 8] = [-1., -0.25, 0., 0.4, 0.8, 1.2, 1.8, 2.3];

pub(super) fn run() {
    let vector = V3::new(0.35, -1.2, 2.7);
    let other = V3::new(-0.7, 0.86, 1.15);
    let frame = Frame { o: V3::new(-3.25, 1.9, 5.7), x: V3::new(0.8, 0.6, 0.), z: V3::new(0.36, -0.48, 0.8) };
    let mut values = vec![vector.dot(other), vector.len()];
    for v in [
        vector.cross(other), vector.unit(), V3::default().unit(), vector + other, vector - other,
        vector * 1.25, -vector, frame.y(), frame.local(vector), frame.world(vector), frame.dir(vector),
        frame.local(frame.world(other)),
    ] {
        values.extend([v.x, v.y, v.z]);
    }
    emit("geom3-frame", &values);

    let mut knots = U.to_vec();
    let mut controls = (0..7).map(|i| {
        let x = i as f64;
        let w = [0.75, 1.3, 1., 0., -0.35, 0.95, 1.2][i];
        [0.6*x - 1., 0.15*x*x, 0.4 - 0.2*x, w]
    }).collect::<Vec<_>>();
    insert_knot(3, &mut knots, &mut controls, 0.65).expect("raise existing knot to degree");
    insert_knot(3, &mut knots, &mut controls, 1.4).expect("insert fresh knot");
    emit_curve("geom3-signed-insert", &knots, &controls);
    let (clamped_knots, clamped_controls) = clamp(3, &knots, &controls).expect("clamp signed curve");
    emit_curve("geom3-signed-clamp", &clamped_knots, &clamped_controls);

    let weight = |u, v| 0.55 + ((3*u + 2*v) % 7) as f64 * 0.16;
    let point = |u, v| {
        let (u, v) = (u as f64, v as f64);
        [0.7*u + 0.1*v, -0.2*u + 0.3*v, 0.05*u*v + 0.04*u*u - 0.02*v*v]
    };
    let patch = Patch {
        u_degree: 3, v_degree: 2, u_count: 7, v_count: 5,
        poles: (0..7).flat_map(|u| (0..5).map(move |v| point(u, v))).collect(),
        weights: Some((0..7).flat_map(|u| (0..5).map(move |v| weight(u, v))).collect()),
        u_knots: U.to_vec(), v_knots: V.to_vec(), analytic: None,
    };
    let clamped = clamp_patch(&patch);
    let mut values = vec![clamped.u_knots.len() as f64, clamped.v_knots.len() as f64];
    values.extend(&clamped.u_knots);
    values.extend(&clamped.v_knots);
    for (&w, p) in clamped.weights.as_ref().unwrap().iter().zip(&clamped.poles) {
        values.extend([p[0], p[1], p[2], w]);
    }
    emit("geom3-clamped-surface-net", &values);

    let exact = patch.nurbs().expect("clamp a native surface");
    let mut values = Vec::new();
    for (u, v) in [(0.2, 0.), (0.2, 0.68), (0.65, 0.4), (0.92, 0.81), (1.1, 0.8), (1.6, 0.33), (1.6, 1.2)] {
        let e = exact.eval(u, v).expect("native surface jet");
        values.extend([u, v]);
        for q in [e.p, e.ps, e.pt] {
            values.extend([q.x, q.y, q.z]);
        }
    }
    emit("geom3-clamped-surface-jet", &values);

    let cells = patch.bezier_pieces(0).expect("decompose the unclamped native surface");
    let mut values = vec![cells.len() as f64];
    for cell in cells {
        values.extend([cell.u0, cell.v0, cell.u1, cell.v1]);
        values.extend(cell.above.map(flag));
        for h in &cell.c {
            values.extend(h);
        }
        for (s, t) in [(0., 0.), (0.31, 0.72), (1., 1.)] {
            let f = cell.evaluate(s, t);
            values.extend(f.point);
            values.extend(f.ds.map(|x| x / (cell.u1-cell.u0)));
            values.extend(f.dt.map(|x| x / (cell.v1-cell.v0)));
        }
    }
    emit("geom3-unclamped-bezier-cells", &values);

    for (name, pole) in [("geom3-false-outer-seam", false), ("geom3-exposed-pole", true), ("geom3-exposed-seam", false)] {
        let seam = name == "geom3-exposed-seam";
        let source = small_patch(pole, seam);
        let bounded = clamp_patch(&source);
        let finite = bounded.bezier_pieces(0).expect("inspect the truly active rectangle");
        let mut values = Vec::from(source.closed().map(flag));
        values.push(flag(source.has_collapsed_edge()));
        values.extend(bounded.closed().map(flag));
        values.push(flag(bounded.has_collapsed_edge()));
        for cell in finite {
            values.extend(cell.above.map(flag));
        }
        emit(name, &values);
    }
}

fn small_patch(pole: bool, seam: bool) -> Patch {
    let poles = (0..4).flat_map(|u| (0..2).map(move |v| {
        let y = v as f64;
        if pole {
            [[0., -y, 0.], [0., y, 0.], [1., y, 0.2], [2., y, 0.5]][u]
        } else if seam {
            [[-1., y, 0.], [1., y, 0.], [2., y, 0.5], [-2., y, -0.5]][u]
        } else {
            [[0., y, 0.], [2., y, 0.4], [-2., y, 1.5], [0., y, 0.]][u]
        }
    })).collect();
    Patch {
        u_degree: 2, v_degree: 1, u_count: 4, v_count: 2, poles, weights: None,
        u_knots: vec![-2., -1., 0., 1., 2., 3., 4.], v_knots: vec![0., 0., 1., 1.], analytic: None,
    }
}

fn clamp_patch(patch: &Patch) -> Patch {
    let mut kv = Vec::new();
    let rows = patch.poles.chunks_exact(patch.v_count).enumerate().map(|(row, points)| {
        let controls = points.iter().enumerate().map(|(col, p)| {
            let w = patch.weights.as_ref().map_or(1., |w| w[row*patch.v_count+col]);
            [w*p[0], w*p[1], w*p[2], w]
        }).collect::<Vec<_>>();
        let (knots, points) = clamp(patch.v_degree, &patch.v_knots, &controls).expect("clamp row");
        kv = knots;
        points
    }).collect::<Vec<_>>();
    let mut ku = Vec::new();
    let nv = rows[0].len();
    let cols = (0..nv).map(|j| {
        let column = rows.iter().map(|r| r[j]).collect::<Vec<_>>();
        let (knots, points) = clamp(patch.u_degree, &patch.u_knots, &column).expect("clamp column");
        ku = knots;
        points
    }).collect::<Vec<_>>();
    let nu = cols[0].len();
    let mut result = patch.clone();
    result.u_count = nu;
    result.v_count = nv;
    result.u_knots = ku;
    result.v_knots = kv;
    result.poles.clear();
    result.weights = Some(Vec::new());
    for i in 0..nu {
        for column in &cols {
            let h = column[i];
            result.poles.push([h[0]/h[3], h[1]/h[3], h[2]/h[3]]);
            result.weights.as_mut().unwrap().push(h[3]);
        }
    }
    result
}

fn emit_curve(name: &str, knots: &[f64], controls: &[[f64; 4]]) {
    let mut values = vec![knots.len() as f64];
    values.extend(knots);
    values.extend(controls.iter().flatten());
    emit(name, &values);
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }
