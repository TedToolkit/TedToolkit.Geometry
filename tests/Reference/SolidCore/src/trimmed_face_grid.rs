#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/cdt.rs"]
#[allow(dead_code)]
mod cdt;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/cutgrid.rs"]
mod cutgrid;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/grid.rs"]
#[allow(dead_code)]
mod grid;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/motorcycle.rs"]
mod motorcycle;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/collar.rs"]
mod collar;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/pieces.rs"]
mod pieces;

use std::ops::Range;

// The native CDT band does not use sizing. These types also compile its other entry points.
#[allow(dead_code)]
mod size {
    use solidcore::Vec3;

    #[derive(Clone, Copy)]
    pub(super) struct Turn {
        pub angle: f64,
        pub floor: f64,
    }
    impl Turn {
        pub(super) fn exceeds(&self, angle: f64, sag: f64) -> bool {
            sag > self.floor && angle > self.angle
        }
    }
    pub(super) type SizeAt<'a> = &'a (dyn Fn(Vec3) -> f64 + Sync);
    pub(super) fn local(h: f64, at: Option<SizeAt<'_>>, p: Vec3) -> f64 {
        match at.map(|f| f(p)) {
            Some(s) if s.is_finite() && s > 0.0 => h.min(s),
            _ => h,
        }
    }
}

fn comp(p: &[f64; 2], d: usize) -> f64 {
    p.get(d).copied().unwrap_or(f64::NAN)
}

pub fn run() -> Result<(), Box<dyn std::error::Error>> {
    let disc = circle([0., 0.], 1., 64, true);
    let axial = lines(-1., 1., 10);
    observe("disc", &disc, &[0..disc.len()], &axial, &axial, &[], [1., 1.]);
    let square = [[0., 0.], [4., 0.], [4., 4.], [0., 4.]];
    let fine = lines(0., 4., 16);
    let mut centered = square.to_vec();
    centered.extend(circle([2., 2.], 1., 32, false));
    let loops = [0..4, 4..36];
    observe("hole", &centered, &loops, &fine, &fine, &[], [1., 1.]);
    let mut shifted = square.to_vec();
    shifted.extend(circle([1.7, 2.3], 1., 32, false));
    let traces = motorcycle::traces(&shifted, &loops, [1., 1.], 0.);
    assert_eq!(traces.len(), 4);
    observe("hole-traces", &shifted, &loops, &fine, &fine, &traces, [1., 1.]);
    let coarse = lines(0., 4., 4);
    let trace = |axis, at, from, to| motorcycle::Trace {
        axis, at, from, to, start: 0, a: [0.; 2], b: [0.; 2], end: motorcycle::End::Boundary(0, 1),
    };
    observe("hanging-nodes", &square, &[0..4], &coarse, &coarse, &[trace(0, 1.5, 1., 2.)], [1., 1.]);
    observe("open-trace", &square, &[0..4], &coarse, &coarse, &[trace(0, 1.5, 1., 2.), trace(1, 1.5, 1., 1.5)], [1., 1.]);
    observe("snapped-traces", &square, &[0..4], &coarse, &coarse,
        &[trace(0, 2.125, 0., 4.), trace(0, 0.05, 0., 4.), trace(0, 2.62, 0., 4.), trace(0, 2.5, 0., 4.)], [1., 1.]);
    let concave = [[0., 0.], [4., 0.], [4., 4.], [2., 4.], [2., 2.], [0., 2.]];
    observe("concave", &concave, &[0..6], &fine, &coarse, &[], [2., 1.]);
    observe("empty", &disc, &[0..disc.len()], &[-1., 1.], &[-1., 1.], &[], [1., 1.]);
    Ok(())
}

pub fn run_traces() -> Result<(), Box<dyn std::error::Error>> {
    let disc = circle([0., 0.], 1., 32, true);
    observe_traces("convex", &disc, &[0..32], [1., 1.], 0.);
    let concave = [[0., 0.], [2., 0.], [2., 1.], [1., 1.], [1., 2.], [0., 2.]];
    observe_traces("reflex", &concave, &[0..6], [1., 1.], 0.);
    observe_traces("invalid-metric", &concave, &[0..6], [1., 0.], 0.);
    let mut single = vec![[0., 0.], [4., 0.], [4., 4.], [0., 4.]];
    single.extend(circle([2., 2.], 1., 32, false));
    observe_traces("one-hole", &single, &[0..4, 4..36], [1., 1.], 0.);
    let two_holes = |offset: f64| {
        let mut points = vec![[0., 0.], [8., 0.], [8., 4.], [0., 4.]];
        points.extend(circle([2., 2.], 1., 32, false));
        points.extend(circle([6., 2. + offset], 1., 32, false));
        points
    };
    let loops = [0..4, 4..36, 36..68];
    observe_traces("head-on", &two_holes(0.), &loops, [1., 1.], 0.);
    observe_traces("crossing", &two_holes(0.5), &loops, [1., 1.], 0.);
    observe_traces("offset-unsnapped", &two_holes(0.125), &loops, [2., 1.5], 0.125);
    observe_traces("offset-snapped", &two_holes(0.125), &loops, [2., 1.5], 0.25);
    let mut three = two_holes(0.5);
    three.extend(circle([4., 3.15], 0.55, 24, false));
    observe_traces("prior-stop", &three, &[0..4, 4..36, 36..68, 68..92], [0.75, 2.], 0.);
    Ok(())
}

pub fn run_pieces() -> Result<(), Box<dyn std::error::Error>> {
    use pieces::{End, Segment};
    let square = [[0., 0.], [1., 0.], [2., 0.], [2., 1.], [2., 2.], [1., 2.], [0., 2.], [0., 1.]];
    let cross: Vec<_> = [1, 3, 5, 7].into_iter().map(|k| Segment { a: End::Node(k), b: End::Point([1., 1.]), count: None }).collect();
    observe_pieces("cross", &square, &[0..8], [2., 1.], 1., false, Some(&cross));
    let junction = [
        Segment { a: End::Node(7), b: End::Node(3), count: Some(5) },
        Segment { a: End::Node(1), b: End::On(0, [1., 1.]), count: None },
    ];
    observe_pieces("junction", &square, &[0..8], [1., 1.], 1., false, Some(&junction));
    let no_cut = [Segment { a: End::Node(0), b: End::Node(1), count: None }];
    observe_pieces("boundary-only", &square, &[0..8], [1., 1.], 1., false, Some(&no_cut));
    let mut holed = square.to_vec();
    holed.extend(circle([0.5, 0.5], 0.2, 12, false));
    let divider = [Segment { a: End::Node(1), b: End::Node(5), count: Some(3) }];
    observe_pieces("untouched-hole", &holed, &[0..8, 8..20], [1., 1.], 1., false, Some(&divider));
    let disc = circle([0., 0.], 3., 32, true);
    observe_pieces("flat-disc", &disc, &[0..32], [1., 1.], 0.5, true, None);
    observe_pieces("ellipse-chart", &disc, &[0..32], [2., 0.75], 0.5, false, None);
    let mut ring = disc.clone();
    ring.extend(circle([0., 0.], 2.5, 24, false));
    observe_pieces("thin-ring", &ring, &[0..32, 32..56], [1., 1.], 0.5, false, None);
    let outer = [[0., 0.], [4., 0.], [8., 0.], [8., 3.], [8., 6.], [4., 6.], [0., 6.], [0., 3.]];
    let mut two = outer.to_vec();
    two.extend(circle([2., 2.75], 0.8, 24, false));
    two.extend(circle([6., 3.25], 0.8, 24, false));
    observe_pieces("two-collars", &two, &[0..8, 8..32, 32..56], [1., 1.], 0.3, false, None);
    let mut nearby = outer.to_vec();
    nearby.extend(circle([3., 3.], 1., 24, false));
    nearby.extend(circle([4.5, 3.], 1., 24, false));
    observe_pieces("overlapping-collars", &nearby, &[0..8, 8..32, 32..56], [1., 1.], 0.25, false, None);
    let concave = [[0., 0.], [2., 0.], [2., 1.], [1., 1.], [1., 2.], [0., 2.]];
    observe_pieces("concave-refusal", &concave, &[0..6], [1., 1.], 0.5, false, None);
    Ok(())
}

fn observe_pieces(name: &str, boundary: &[[f64; 2]], loops: &[Range<usize>], scale: [f64; 2], seed: f64,
    flat: bool, manual: Option<&[pieces::Segment]>) {
    let mut row = Vec::new();
    row.extend(scale);
    row.extend([seed, if flat { 1. } else { 0. }, boundary.len() as f64]);
    row.extend(boundary.iter().flatten().copied());
    row.push(loops.len() as f64);
    for r in loops {
        row.extend([r.start as f64, r.len() as f64]);
    }
    if let Some(manual) = manual {
        write_segments(&mut row, Some(manual));
    } else {
        row.push(-1.);
    }
    let planned;
    let segments = match manual {
        Some(given) => Some(given),
        None => {
            planned = collar::segments(boundary, loops, scale, seed, flat);
            planned.as_deref()
        }
    };
    write_segments(&mut row, segments);
    let result = segments.and_then(|cuts| pieces::cut(boundary, loops, cuts, scale, &|_, _, a, b| {
        match (a.is_finite(), b.is_finite()) {
            (true, false) => vec![0.25, 0.625],
            (false, true) => vec![0.375, 0.75],
            _ => vec![0.5],
        }
    }));
    if let Some((extra, pieces)) = result {
        row.push(extra.len() as f64);
        row.extend(extra.into_iter().flatten());
        row.push(pieces.len() as f64);
        for p in pieces {
            row.push(p.ring.len() as f64);
            row.extend(p.ring.iter().copied().map(f64::from));
            row.push(p.holes.len() as f64);
            for hole in p.holes {
                row.push(hole.len() as f64);
                row.extend(hole.iter().copied().map(f64::from));
            }
        }
    } else {
        row.push(-1.);
    }
    print_row(name, row);
}

fn write_segments(row: &mut Vec<f64>, segments: Option<&[pieces::Segment]>) {
    let Some(segments) = segments else {
        row.push(-1.);
        return;
    };
    row.push(segments.len() as f64);
    for s in segments {
        for end in [s.a, s.b] {
            match end {
                pieces::End::Node(i) => row.extend([0., f64::from(i), 0., 0.]),
                pieces::End::Point([x, y]) => row.extend([1., -1., x, y]),
                pieces::End::On(i, [x, y]) => row.extend([2., i as f64, x, y]),
            }
        }
        row.push(s.count.map_or(-1., |n| n as f64));
    }
}

fn observe_traces(name: &str, boundary: &[[f64; 2]], loops: &[Range<usize>], scale: [f64; 2], snap: f64) {
    let mut row = Vec::new();
    row.extend(scale);
    row.extend([snap, boundary.len() as f64]);
    row.extend(boundary.iter().flatten().copied());
    row.push(loops.len() as f64);
    for r in loops {
        row.extend([r.start as f64, r.len() as f64]);
    }
    let traces = motorcycle::traces(boundary, loops, scale, snap);
    row.push(traces.len() as f64);
    for t in traces {
        row.extend([t.axis as f64, t.at, t.from, t.to, t.start as f64, t.a[0], t.a[1], t.b[0], t.b[1]]);
        match t.end {
            motorcycle::End::Boundary(a, b) => row.extend([0., a as f64, b as f64]),
            motorcycle::End::Trace(i) => row.extend([1., i as f64, -1.]),
            motorcycle::End::HeadOn(i) => row.extend([2., i as f64, -1.]),
        }
    }
    print_row(name, row);
}

fn lines(a: f64, b: f64, count: usize) -> Vec<f64> {
    (0..=count).map(|k| a + (b - a) * k as f64 / count as f64).collect()
}

fn circle(c: [f64; 2], r: f64, count: usize, ccw: bool) -> Vec<[f64; 2]> {
    (0..count).map(|k| {
        let a = std::f64::consts::TAU * k as f64 / count as f64 * if ccw { 1. } else { -1. };
        [c[0] + r * a.cos(), c[1] + r * a.sin()]
    }).collect()
}

fn observe(name: &str, boundary: &[[f64; 2]], loops: &[Range<usize>], u: &[f64], v: &[f64],
    traces: &[motorcycle::Trace], scale: [f64; 2]) {
    let mut row = Vec::new();
    row.extend(scale);
    row.push(boundary.len() as f64);
    row.extend(boundary.iter().flatten().copied());
    row.push(loops.len() as f64);
    for r in loops {
        row.extend([r.start as f64, r.len() as f64]);
    }
    for lines in [u, v] {
        row.push(lines.len() as f64);
        row.extend_from_slice(lines);
    }
    row.push(traces.len() as f64);
    for t in traces {
        row.extend([t.axis as f64, t.at, t.from, t.to]);
    }
    if let Some((extra, triangles)) = cutgrid::cut_grid(boundary, loops, u, v, traces, scale) {
        row.push(extra.len() as f64);
        row.extend(extra.into_iter().flatten());
        row.push(triangles.len() as f64);
    } else {
        row.push(-1.);
    }
    print_row(name, row);
}

fn print_row(name: &str, row: Vec<f64>) {
    print!("{name}");
    for value in row {
        print!("\t{value:.17e}");
    }
    println!();
}
