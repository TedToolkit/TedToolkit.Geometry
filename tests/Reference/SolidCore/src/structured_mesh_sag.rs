#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/poles.rs"]
#[allow(dead_code)]
mod poles;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/sag.rs"]
mod sag;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/seam.rs"]
#[allow(dead_code)]
mod seam;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/tangle.rs"]
#[allow(dead_code)]
mod tangle;

use crate::surface_grid_subdivision::{size, uv};
use solidcore::Vec3;
use solidcore::eval::plan::EvalSurface;

fn comp(p: &[f64; 2], d: usize) -> f64 {
    p.get(d).copied().unwrap_or(f64::NAN)
}

fn rot3<T>(mut a: [T; 3], k: usize) -> [T; 3] {
    a.rotate_left(k % 3);
    a
}

pub(crate) fn eval_message(error: solidcore::eval::EvalError) -> String {
    format!("{error:?}")
}

pub fn run() -> Result<(), Box<dyn std::error::Error>> {
    let quadratic = |saddle| {
        let mut ctrl = Vec::new();
        for v in 0..=2 {
            for u in 0..=2 {
                let z = if saddle {
                    1.1 * f64::from(u) * f64::from(v) * 0.25 + if u == 2 { 0.25 } else { 0. }
                } else {
                    (if u == 2 { 0.9 } else { 0. }) + (if v == 2 { 0.2 } else { 0. })
                };
                ctrl.push([f64::from(u) * 0.5, f64::from(v) * 0.5, z, 1.]);
            }
        }
        let knots = vec![0., 0., 0., 1., 1., 1.];
        EvalSurface::nurbs([2, 2], [knots.clone(), knots], [3, 3], ctrl)
    };
    let chart = [[0., 0.], [0.9, 0.1], [1., 1.], [0.1, 0.8]];
    let left = [[0, 1, 2], [0, 2, 3]];
    let right = [[0, 1, 3], [1, 2, 3]];
    observe("curved", quadratic(false), &chart, &left, 0.02, 80, true, false);
    observe("settled", quadratic(false), &chart, &left, 0.145, 80, true, false);
    observe("budget", quadratic(false), &chart, &left, 0.002, 2, true, false);
    observe("flip-left", quadratic(true), &chart, &left, 1., 20, true, false);
    observe("flip-right", quadratic(true), &chart, &right, 1., 20, true, false);
    let plane = EvalSurface::Plane { origin: Vec3::ZERO, du: Vec3::X, dv: Vec3::Y };
    observe("held", plane, &chart, &left, 0.01, 20, true, true);
    let weight = std::f64::consts::FRAC_1_SQRT_2;
    let cone = EvalSurface::nurbs([1, 2], [vec![0., 0., 1., 1.], vec![0., 0., 0., 1., 1., 1.]], [2, 3],
        vec![[0., 0., 0., 1.], [1., 0., 2., 1.], [0., 0., 0., weight], [weight, weight, 2. * weight, weight],
            [0., 0., 0., 1.], [0., 1., 2., 1.]]);
    observe("pole", cone, &[[0., 0.], [1., 0.], [1., 1.], [0., 1.]], &left, 0.035, 20, false, false);
    Ok(())
}

pub fn run_refinement_reports() -> Result<(), Box<dyn std::error::Error>> {
    let mut controls = Vec::new();
    for v in [0., 1.] {
        controls.extend([[0., v, 0., 1.], [0.5, v, 0., 1.], [1., v, 0.03, 1.]]);
    }
    let curve = EvalSurface::nurbs([2, 1], [vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]], [3, 2], controls);
    let chart = [[0., 0.], [1., 0.], [1., 1.], [0., 1.], [0.5, 0.5]];
    let fan = [[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]];
    emit_refinement_report("budget-met", curve.clone(), &chart, &fan, 0.02)?;
    emit_refinement_report("budget-exceeded", curve, &chart, &fan, 0.002)?;

    let linear = vec![0., 0., 1., 1.];
    let signed = EvalSurface::nurbs([1, 1], [linear.clone(), linear], [2, 2],
        vec![[0., 0., 0., 1.], [-1., 0., 0., -1.], [0., 1., 0., 1.], [-1., -1., 0., -1.]]);
    emit_refinement_report("missing-shared-probes", signed, &chart[..4], &[[0, 1, 2], [0, 2, 3]], 0.02)?;
    for (name, u, v, cap) in [("oversize-square", 545, 545, 150_000), ("oversize-strip", 101, 2, 9), ("below-cap", 12, 13, 156)] {
        let [a, b, c, d] = super::structured_face_grid::limit_counts(u, v, cap);
        println!("{name}\t{cap}\t{a}\t{b}\t{c}\t{d}");
    }
    Ok(())
}

fn emit_refinement_report(name: &str, surface: EvalSurface, chart: &[[f64; 2]], facets: &[[u32; 3]], tolerance: f64)
    -> Result<(), Box<dyn std::error::Error>> {
    let face = poles::Face::new(surface, 0.);
    let poles = sag::Poles::new(&face, 0.);
    let fixed = chart[..4].iter().map(|q| face.derivs(q[0], q[1]).map(|(p, _, _)| p))
        .collect::<Option<Vec<_>>>().ok_or("A boundary node did not evaluate")?;
    let (mut uv, mut tris) = (chart.to_vec(), facets.to_vec());
    let refined = sag::refine(&face, tolerance, &poles, &fixed, &mut uv, &mut tris, 0);
    let (sag, unmeasured) = sag::worst(&face, &poles, &fixed, &uv, &tris);
    let caps = if refined.capped { vec![solidcore_tess::Cap::Refine] } else { vec![] };
    let report = solidcore_tess::OverTolerance { face: 0, sag, unmeasured, tol: tolerance,
        within: sag <= tolerance && unmeasured == 0, caps };
    println!("{name}\t{:.17e}\t{:.17e}\t{}\t{}\t{}", report.tol, report.sag, report.unmeasured,
        u8::from(report.within), report.caps.len());
    Ok(())
}

pub fn run_pole_ranges() -> Result<(), Box<dyn std::error::Error>> {
    let clip = |name, uv, tolerance, closed| {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let corners = [[1., 0.], [1., 1.], [0., 1.], [-1., 1.], [-1., 0.], [-1., -1.], [0., -1.], [1., -1.], [1., 0.]];
        let count = if closed { 9 } else { 3 };
        let mut controls = Vec::new();
        for (i, [x, y]) in corners[..count].iter().copied().enumerate() {
            let weight = if i % 2 == 0 { 1. } else { w };
            controls.extend([[0., 0., 0., weight], [weight * x, weight * y, 2. * weight, weight]]);
        }
        let knots = if closed { vec![0., 0., 0., 1., 1., 2., 2., 3., 3., 4., 4., 4.] } else { vec![0., 0., 0., 1., 1., 1.] };
        let surface = EvalSurface::nurbs([1, 2], [vec![0., 0., 1., 1.], knots], [2, count], controls);
        let face = poles::Face::new(surface, tolerance);
        let query = if name == "invalid" { [f64::NAN, 0.] } else { uv };
        let result = face.pole(query, 1, 0.);
        let refusal = face.refusal();
        let distance = refusal.as_deref().and_then(|s| s.split_once("about "))
            .and_then(|(_, text)| text.split_whitespace().next()).and_then(|token| token.parse::<f64>().ok()).unwrap_or(-1.);
        print!("{name}");
        for value in [f64::from(closed as u8), tolerance, uv[0], uv[1], f64::from(result as u8),
            f64::from(refusal.is_some() as u8), distance] {
            print!("\t{value:.17e}");
        }
        println!();
    };
    clip("near-apex", [-0.0001, 0.2], 0.001, false);
    clip("far-apex", [-0.0001, 0.2], 0., false);
    clip("near-rim", [1.001, 0.5], 0.003, false);
    clip("far-rim", [1.001, 0.5], 0.001, false);
    clip("near-corner", [1.001, -0.001], 0.004, false);
    clip("far-corner", [1.001, -0.001], 0.003, false);
    clip("zero-speed", [0., -0.3], 0., false);
    clip("wrapped", [-0.0001, 4.25], 0.001, true);
    clip("wrapped-off", [-0.0001, -3.75], 0., true);
    clip("invalid", [0., 0.], 0., false);
    Ok(())
}

pub fn run_boundary_events() -> Result<(), Box<dyn std::error::Error>> {
    let near = 1. / (1u32 << 20) as f64;
    let outer = [[0., 0.], [2., 0.], [2., 2.], [0., 2.]];
    let through = [[near, -1.], [1.2, 1.], [0.5, 1.5], [near, 1.]];
    observe_events("near-end-crossings", 0, &[&outer, &through], false);
    let touch = [[near, 0.], [0.5, 1.], [0.125, 1.25]];
    observe_events("endpoint-touch", 0, &[&outer, &touch], false);
    observe_events("coincident-spatial", 0, &[&outer, &touch], true);
    let overlap = [[0.5, 0.], [1.5, 0.], [1.5, 1.], [0.5, 1.]];
    observe_events("collinear-overlap", 0, &[&outer, &overlap], false);
    let bow = [[0., 0.], [2., 2.], [0., 2.], [2., 0.]];
    observe_events("self-crossing", 0, &[&bow], false);
    let first = [[0.25, 6.], [0.25, 0.3], [0.85, 0.56], [0.85, 6.1]];
    let second = [[0.1, 6.22], [0.5, 6.22], [0.47, 6.08], [0.1, 6.08]];
    observe_events("wrapped-cylinder", 1, &[&first, &second], false);
    let second_lifted: Vec<_> = second.iter().map(|[u, v]| [*u, *v + std::f64::consts::TAU * 2.]).collect();
    observe_events("lifted-cylinder", 1, &[&first, &second_lifted], false);
    let apex_loop = [[0., 0.], [0.7, 0.3], [0.9, 0.8], [0., 0.93]];
    let crossing = [[0.1, 0.1], [0.6, 0.1], [0.45, 0.75], [0.1, 0.82]];
    observe_events("regular-cylinder", 1, &[&apex_loop, &crossing], false);
    observe_events("collapsed-cone", 2, &[&apex_loop, &crossing], false);
    Ok(())
}

pub fn run_periodic_seams() -> Result<(), Box<dyn std::error::Error>> {
    observe_seam("cylinder", false, false, false, false, 1, 0.02, 0.8, 0.);
    observe_seam("swapped", true, false, false, false, 1, 0.02, 0.8, 0.);
    observe_seam("split-hole", false, false, true, false, 1, 0.02, 0.8, 0.);
    observe_seam("lifted-hole", false, false, true, true, 1, 0.02, 0.8, 0.);
    observe_seam("curved-meridian", false, true, false, false, 1, 0.01, 20., 0.18);
    observe_seam("node-cap", false, false, false, false, 1, 0.02, 1e-8, 0.);
    observe_seam("two-turns", false, false, false, false, 2, 0.02, 0.8, 0.);
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn observe_seam(name: &str, swap: bool, curved: bool, hole: bool, lifted: bool, turns: usize, tol: f64, h: f64, angle: f64) {
    use solidcore::eval::plan::EvalCurve;
    use std::f64::consts::TAU;
    let profile = if curved {
        EvalCurve { degree: 2, knots: vec![0., 0., 0., 1., 1., 1.],
            ctrl: vec![[3., 0., 0., 1.], [4.3, 0., 3., 1.], [2.3, 0., 7., 1.]] }
    } else {
        EvalCurve { degree: 1, knots: vec![0., 0., 1., 1.], ctrl: vec![[3., 0., 0., 1.], [3., 0., 9., 1.]] }
    };
    let surface = EvalSurface::Revolved { profile, origin: Vec3::ZERO, axis: Vec3::Z,
        transform: [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.]], swap };
    let d = if swap { 0 } else { 1 };
    let mut loops = Vec::new();
    let angular = [0.15, 0.75, 1.25, 4., 4.65, 5.43, 6.0];
    let mut lower = Vec::new();
    for turn in 0..turns {
        lower.extend(angular.iter().map(|&x| [x + TAU * turn as f64, 0.]));
    }
    let upper: Vec<_> = lower.iter().rev().map(|q| [q[0] + if lifted { TAU * 2. } else { 0. }, 1.]).collect();
    let add = |loops: &mut Vec<seam::Loop>, mut chart: Vec<[f64; 2]>| {
        if !swap {
            chart.reverse();
        }
        let uv: Vec<_> = chart.into_iter().map(|[x, y]| if swap { [x, y] } else { [y, x] }).collect();
        let pts = uv.iter().map(|q| surface.eval(q[0], q[1]).0).collect();
        loops.push(seam::Loop { uv, pts });
    };
    add(&mut loops, lower);
    add(&mut loops, upper);
    if hole {
        let dx = if lifted { -TAU } else { 0. };
        add(&mut loops, vec![[1.25 + dx, 0.33], [1.25 + dx, 0.62], [4. + dx, 0.62], [4. + dx, 0.33]]);
    }
    let rules = size::Rules { tol, max_len: h, turn: (angle > 0.).then_some(size::Turn { angle, floor: 0.001 * tol }) };
    let mut row = vec![d as f64, f64::from(curved as u8), TAU, tol, h, angle, loops.len() as f64];
    for l in &loops {
        let first = l.uv[0];
        let last = *l.uv.last().expect("nonempty loop");
        row.extend([first[0], first[1], last[0], last[1], seam::drift(l, d, TAU)]);
    }
    if let Some(result) = seam::cut(&surface, &loops, d, TAU, &rules, h) {
        let left = result.iter().flat_map(|l| l.uv.iter().map(|q| q[d])).fold(f64::INFINITY, f64::min);
        let right = left + TAU;
        let mut a: Vec<_> = result.iter().flat_map(|l| l.uv.iter().zip(&l.pts))
            .filter(|(q, _)| q[d] == left).map(|(q, p)| (q[1-d], *p)).collect();
        let mut b: Vec<_> = result.iter().flat_map(|l| l.uv.iter().zip(&l.pts))
            .filter(|(q, _)| q[d] == right).map(|(q, p)| (q[1-d], *p)).collect();
        a.sort_by(|p, q| p.0.total_cmp(&q.0));
        b.sort_by(|p, q| p.0.total_cmp(&q.0));
        assert_eq!(a, b, "the two seam sides share parameter stations and spatial samples");
        let spans: &[[f64; 2]] = if hole { &[[0., 0.33], [0.62, 1.]] } else { &[[0., 1.]] };
        row.extend([left, spans.len() as f64]);
        for &[lo, hi] in spans {
            let interior: Vec<_> = a.iter().map(|p| p.0).filter(|y| *y > lo + 1e-14 && *y < hi - 1e-14).collect();
            row.extend([lo, hi, interior.len() as f64]);
            if interior.len() > 256 {
                row.extend([interior[0], interior[interior.len()/2], *interior.last().unwrap()]);
            } else {
                row.extend(interior);
            }
        }
    } else {
        row.push(-1.);
    }
    print!("{name}");
    for value in row {
        print!("\t{value:.17e}");
    }
    println!();
}

fn observe_events(name: &str, kind: usize, chart: &[&[[f64; 2]]], coincident: bool) {
    use solidcore::eval::plan::EvalCurve;
    let surface = if kind == 0 {
        EvalSurface::Plane { origin: Vec3::ZERO, du: Vec3::X, dv: Vec3::Y }
    } else {
        let r0 = if kind == 2 { 0. } else { 3. };
        EvalSurface::Revolved {
            profile: EvalCurve { degree: 1, knots: vec![0., 0., 1., 1.], ctrl: vec![[r0, 0., 0., 1.], [3., 0., 4., 1.]] },
            origin: Vec3::ZERO, axis: Vec3::Z,
            transform: [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.]], swap: false,
        }
    };
    let face = poles::Face::new(surface, 0.);
    let period = uv::domain(&face).period.map(|p| p.unwrap_or(0.));
    let mut loops = Vec::new();
    let mut row = vec![kind as f64, period[0], period[1], chart.len() as f64];
    for (li, points) in chart.iter().enumerate() {
        row.push(points.len() as f64);
        let mut spatial = Vec::new();
        for (i, [u, v]) in points.iter().copied().enumerate() {
            // Apart from the requested contact, the generated boundary identities are distinct.
            let p = if coincident && li == 1 && i == 0 { Vec3::ZERO } else { Vec3::new(li as f64, i as f64, 0.) };
            row.extend([u, v, p.x, p.y, p.z]);
            spatial.push(p);
        }
        loops.push(seam::Loop { uv: points.to_vec(), pts: spatial });
    }
    let events = tangle::events(&face, 0., &loops);
    assert!(face.refusal().is_none(), "{name}: {:?}", face.refusal());
    row.push(events.len() as f64);
    for item in events {
        row.extend([item.at.0 as f64, item.at.1 as f64, item.other.0 as f64, item.other.1 as f64,
            item.end.map_or(-1., |i| i as f64), item.fraction]);
    }
    print!("{name}");
    for value in row {
        print!("\t{value:.17e}");
    }
    println!();
}

fn observe(name: &str, surface: EvalSurface, boundary: &[[f64; 2]], initial: &[[u32; 3]],
    tolerance: f64, budget: usize, flip: bool, displaced: bool) {
    let face = poles::Face::new(surface, 0.);
    let poles = sag::Poles::new(&face, 0.);
    let mut fixed: Vec<_> = boundary.iter().map(|q| face.derivs(q[0], q[1]).unwrap().0).collect();
    if displaced {
        fixed[0].z += 0.08;
    }
    let mut uv = boundary.to_vec();
    let mut triangles = initial.to_vec();
    let (before, _) = sag::worst(&face, &poles, &fixed, &uv, &triangles);
    let result = sag::refine(&face, tolerance, &poles, &fixed, &mut uv, &mut triangles, budget);
    if flip {
        sag::flip(&face, tolerance, &poles, &fixed, &uv, &mut triangles);
    }
    let (after, missing) = sag::worst(&face, &poles, &fixed, &uv, &triangles);
    let residual = result.boundary_has_residual(&face, tolerance, &poles, &fixed, &uv, &triangles);
    let mut row = vec![tolerance, budget as f64, f64::from(flip as u8)];
    row.push(boundary.len() as f64);
    for (q, p) in boundary.iter().zip(&fixed) {
        row.extend([q[0], q[1], p.x, p.y, p.z]);
        row.extend([0, 1].map(|axis| f64::from(face.pole(*q, axis, 0.) as u8)));
    }
    row.push(initial.len() as f64);
    row.extend(initial.iter().flatten().copied().map(f64::from));
    row.extend([before, after, missing as f64, f64::from(result.capped as u8), f64::from(residual as u8)]);
    let extra = &uv[boundary.len()..];
    row.push(extra.len() as f64);
    row.extend(extra.iter().flatten().copied());
    row.push(triangles.len() as f64);
    row.extend(triangles.into_iter().flatten().map(f64::from));
    print!("{name}");
    for value in row {
        print!("\t{value:.17e}");
    }
    println!();
}
