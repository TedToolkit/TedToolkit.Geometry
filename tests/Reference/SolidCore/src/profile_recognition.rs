use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};
use solidcore_ops::prism::{LoopPlacement, certified_round_wall_turn, conic_ellipse, loop_circle, loop_ellipse, loop_placement};
use solidcore_record::{Loop2, Seg2, Vec2};

pub(super) fn run() {
    let c = p(1e12, -1e12);
    let path = Loop2 { segs: vec![arc(c, 10., 0., PI), arc(c, 10., 3. * PI, PI)] };
    let reversed = reverse(&path);
    let rotated = Loop2 { segs: vec![path.segs[1], path.segs[0]] };
    let distant = 2.0_f64.powi(49);
    let gapped = Loop2 { segs: vec![arc(c, 10., distant, PI), arc(c, 10., distant + PI + 0.125, PI)] };
    let waver = Loop2 { segs: vec![arc(c, 10., 0., PI), arc(c, 10., PI, -PI)] };
    let different_support = Loop2 { segs: vec![arc(c, 10., 0., PI), arc(c, 10.0_f64.next_up(), PI, PI)] };
    let multi = Loop2 { segs: vec![arc(c, 10., 0., TAU), arc(c, 10., TAU, TAU)] };
    let thirds = Loop2 { segs: (0..3).map(|i| arc(c, 10., 100. + f64::from(i) * (TAU / 3.), TAU / 3.)).collect() };
    let huge = Loop2::circle_from(c, 10., 1e20);
    let circles = [path, reversed, rotated, thirds, gapped, waver, different_support, multi, huge, Loop2::default(),
        Loop2::circle_from(c, 10., -100.), Loop2 { segs: vec![arc(c, 10., 0., TAU + 1e-13)] }];
    let mut values = Vec::new();
    for ring in circles {
        if let Some((center, radius)) = loop_circle(&ring) {
            values.extend([1., center.x, center.y, radius]);
        } else {
            values.push(0.);
        }
    }
    super::row("profile-recognition-circles", values);

    let vertices = [p(2., 0.), p(0., 2.), p(-2., 0.), p(0., -2.)];
    let winding_cases = [
        vertices.to_vec(), vertices.into_iter().rev().collect(), [vertices.as_slice(), &vertices].concat(),
        vec![vertices[0], vertices[1], vertices[0], vertices[3]],
        vec![vertices[0], vertices[2], vertices[3]],
        vec![vertices[1], vertices[1], vertices[2], vertices[3]],
        vec![vertices[0], vertices[1]],
    ];
    super::row("profile-recognition-winding", winding_cases.iter().map(|pts| certified_round_wall_turn(pts, Vec2::ZERO).unwrap_or(0.)));

    let three = unequal(true);
    let four = unequal(false);
    let mut weight = three.clone();
    if let Seg2::Conic { w, .. } = &mut weight.segs[1] { *w = w.next_up(); }
    let mut apex = three.clone();
    if let Seg2::Conic { apex, .. } = &mut apex.segs[0] { apex.x += 1e-8; }
    let mut vertex = three.clone();
    if let Seg2::Conic { b, .. } = &mut vertex.segs[0] { b.x += 1e-8; }
    let mut mix = three.clone();
    mix.segs[1] = reverse_segment(mix.segs[1]);
    let far = 2.0_f64.powi(52);
    let mut asymmetric = quarters(p(far, far), p(8., 0.), p(0., 2.));
    if let Seg2::Conic { a, .. } = &mut asymmetric.segs[0] { a.x += 1.; }
    for (name, path) in [
        ("quarters", quarters(p(3., -2.), p(5., 0.), p(0., 2.))),
        ("quarters-inclined", quarters(p(3., -2.), p(4., 3.), p(-1., 2.))),
        ("three", three.clone()), ("four", four.clone()),
        ("far", map(&three, |x| x + p(far, far))),
        ("inclined", map(&four, |q| p(3. * q.x - 4. * q.y, 4. * q.x + 3. * q.y))),
        ("changed-weight", weight), ("changed-apex", apex), ("changed-vertex", vertex), ("mixed", mix),
        ("twice", Loop2 { segs: [three.segs.as_slice(), &three.segs].concat() }),
        ("far-asymmetric", asymmetric),
    ] {
        let mut values = Vec::new();
        for mut variant in [path.clone(), reverse(&path)] {
            for _ in 0..variant.segs.len() {
                if let Some((center, major, ratio)) = loop_ellipse(&variant) {
                    values.extend([1., center.x, center.y, major.x, major.y, ratio]);
                } else {
                    values.push(0.);
                }
                variant.segs.rotate_left(1);
            }
        }
        super::row(&format!("profile-recognition-ellipse-{name}"), values);
    }

    for (name, a, apex, b, weight) in [
        ("w02", p(0., -2.), p(4., 0.), p(0., 2.), 0.2),
        ("w05", p(0., -2.), p(4., 0.), p(0., 2.), 0.5),
        ("w08", p(0., -2.), p(4., 0.), p(0., 2.), 0.8),
        ("reverse", p(0., 2.), p(4., 0.), p(0., -2.), 0.5),
        ("quarter", p(8., -2.), p(8., 0.), p(3., 0.), FRAC_1_SQRT_2),
        ("near-parabolic", p(1., 0.), p(1., 1.), p(0., 1.), 1. - 1e-7),
        ("hyperbolic", p(1., 0.), p(1., 1.), p(0., 1.), 1.2),
        ("lost-displacement", p(far + 4., 0.), p(far + 4., 2.), p(far + 1., 2.), FRAC_1_SQRT_2),
        ("degenerate", p(0., 0.), p(1., 0.), p(2., 0.), 0.5),
    ] {
        let values = conic_ellipse(a, apex, b, weight).map_or(vec![0.], |arc| {
            vec![1., arc.center.x, arc.center.y, arc.major.x, arc.major.y, arc.ratio, arc.start, arc.end]
        });
        super::row(&format!("profile-recognition-conic-{name}"), values);
    }
    positions();
}

fn positions() {
    let tol = 1e-7;
    let unit = Loop2 { segs: (0..4).map(|i| arc(Vec2::ZERO, 1., -f64::from(i) * FRAC_PI_2, -FRAC_PI_2)).collect() };
    let whole = Loop2::circle(Vec2::ZERO, 1.);
    let inner = rect(0.5, -0.5, 0.6, -0.4);
    let outer = rect(0.8, -0.8, 0.9, -0.7);
    let square = rect(0., 0., 10., 10.);
    let split = Loop2::polygon(&[p(0.,0.), p(4.,0.), p(10.,0.), p(10.,10.), p(0.,10.)]);
    let small = rect(2., 2., 8., 8.);
    let tangent_line = rect(-0.3, 1., 0.3, 2.);
    let clearance_line = rect(-0.3, 1. + 2. * tol, 0.3, 2.);
    let cases = [
        (&inner, &unit, tol), (&reverse(&inner), &unit, tol), (&outer, &unit, tol),
        (&whole, &unit, tol), (&unit, &whole, tol),
        (&Loop2::circle(Vec2::ZERO, 1. + tol * 0.5), &unit, tol),
        (&Loop2::circle(Vec2::ZERO, 1. + tol * 2.), &unit, tol),
        (&Loop2::circle(p(0.8, 0.), 0.5), &unit, tol), (&Loop2::circle(p(0.5, 0.), 0.5), &unit, tol),
        (&square, &split, tol), (&reverse(&split), &square, tol), (&rect(0., 0., 10., 5.), &square, tol),
        (&small, &square, tol), (&square, &small, tol), (&tangent_line, &unit, tol), (&clearance_line, &unit, tol),
        (&unequal(true), &unit, tol), (&inner, &unit, 0.), (&inner, &unit, f64::NAN),
        (&Loop2::default(), &unit, tol),
    ];
    super::row("profile-loop-placement", cases.into_iter().map(|(a, b, t)| match loop_placement(a, b, t) {
        None => -1., Some(LoopPlacement::Inside) => 0., Some(LoopPlacement::Outside) => 1.,
        Some(LoopPlacement::Coincident) => 2., Some(LoopPlacement::Crossing) => 3.,
    }));
}

fn p(x: f64, y: f64) -> Vec2 { Vec2::new(x, y) }
fn arc(center: Vec2, radius: f64, start: f64, sweep: f64) -> Seg2 { Seg2::Arc { center, radius, start, sweep } }
fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop2 {
    Loop2::polygon(&[p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)])
}
fn reverse(path: &Loop2) -> Loop2 {
    Loop2 { segs: path.segs.iter().copied().rev().map(reverse_segment).collect() }
}
fn reverse_segment(segment: Seg2) -> Seg2 {
    match segment {
        Seg2::Line { a, b } => Seg2::Line { a: b, b: a },
        Seg2::Arc { center, radius, start, sweep } => arc(center, radius, start + sweep, -sweep),
        Seg2::Conic { a, apex, b, w } => Seg2::Conic { a: b, apex, b: a, w },
        _ => unreachable!(),
    }
}
fn quarters(center: Vec2, u: Vec2, v: Vec2) -> Loop2 {
    let axes = [u, v, -u, -v];
    Loop2 { segs: (0..4).map(|i| Seg2::Conic { a: center + axes[i],
        apex: (center + axes[i]) + axes[(i + 1) % 4], b: center + axes[(i + 1) % 4], w: FRAC_1_SQRT_2 }).collect() }
}
fn unequal(three: bool) -> Loop2 {
    let pieces = if three {
        vec![(p(15., 0.), p(15., 40.), p(-9., 16.), 0.4472135954999579),
             (p(-9., 16.), p(-25., 0.), p(-9., -16.), 0.6),
             (p(-9., -16.), p(15., -40.), p(15., 0.), 0.4472135954999579)]
    } else {
        vec![(p(9., -16.), p(25., 0.), p(9., 16.), 0.6),
             (p(9., 16.), p(0., 25.), p(-9., 16.), 0.8),
             (p(-9., 16.), p(-25., 0.), p(-9., -16.), 0.6),
             (p(-9., -16.), p(0., -25.), p(9., -16.), 0.8)]
    };
    Loop2 { segs: pieces.into_iter().map(|(a, apex, b, w)| Seg2::Conic { a, apex, b, w }).collect() }
}
fn map(path: &Loop2, transform: impl Fn(Vec2) -> Vec2) -> Loop2 {
    Loop2 { segs: path.segs.iter().map(|segment| match *segment {
        Seg2::Conic { a, apex, b, w } => Seg2::Conic { a: transform(a), apex: transform(apex), b: transform(b), w },
        _ => unreachable!(),
    }).collect() }
}
