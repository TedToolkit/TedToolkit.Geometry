#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/grid.rs"]
mod grid;

pub(crate) fn limit_counts(u: usize, v: usize, cap: usize) -> [usize; 4] {
    let mut us: Vec<_> = (0..u).map(|i| i as f64).collect();
    let mut vs: Vec<_> = (0..v).map(|i| i as f64).collect();
    grid::thin(&mut us, &mut vs, cap);
    [u, v, us.len(), vs.len()]
}

pub fn run() -> Result<(), Box<dyn std::error::Error>> {
    compare("single-center", &square(1), &[0.5], &[0.5], None);
    compare("multi-cell", &square(5), &[0.3, 0.6], &[0.2, 0.4, 0.8], None);
    compare("dense-boundary", &square(13), &[0.5], &[0.1, 0.9], None);
    let mut reordered = square(5);
    reordered.rotate_left(2);
    reordered.reverse();
    compare("reversed-rotated", &reordered, &[0.3, 0.6], &[0.2, 0.4, 0.8], None);
    let pole = [[0., 0.], [0.5, 0.], [1., 0.], [1., 1.], [0., 1.]];
    compare("pole-side", &pole, &[0.5], &[0.5], None);
    compare("folded-grid", &pole, &[0.5], &[1.], None);
    let strip = [[0., 0.], [0.25, 0.], [0.5, 0.], [0.75, 0.], [1., 0.], [1., 1.], [0.5, 1.], [0., 1.]];
    compare("strip-u", &strip, &[], &[], Some(0));
    compare("strip-cross-sampled", &strip, &[], &[], Some(1));
    let transposed: Vec<_> = strip.iter().rev().map(|&[x, y]| [y, x]).collect();
    compare("strip-v", &transposed, &[], &[], Some(1));
    for (name, offset) in [("strip-exact", 0.), ("strip-below", -1e-14), ("strip-above", 1e-14)] {
        let fraction = |i: usize| i as f64 / 5.;
        let mut moved: Vec<_> = (0..6).map(|i| [fraction(i), 0.]).collect();
        moved.extend((0..6).rev().map(|i| [fraction(i) + if i > 0 && i < 5 { offset } else { 0. }, 1.]));
        compare(name, &moved, &[], &[], Some(0));
    }
    let pentagon = [[0., 0.], [1., 0.], [1., 0.5], [0.5, 1.], [0., 1.]];
    compare("pentagon", &pentagon, &[], &[], None);
    let backtracks = [[0., 0.], [0.6, 0.], [0.5, 0.], [1., 0.], [1., 1.], [0., 1.]];
    compare("backtracking-side", &backtracks, &[], &[], None);
    let mut us: Vec<_> = (0..=100).map(f64::from).collect();
    let mut vs = vec![0., 1.];
    grid::thin(&mut us, &mut vs, 9);
    print("thin", std::iter::once(us.len() as f64).chain(us).chain(vs));
    print("midpoint", grid::interior(vec![2., 3.], (2., 3.)));
    Ok(())
}

fn square(k: usize) -> Vec<[f64; 2]> {
    let fraction = |i: usize| i as f64 / k as f64;
    (0..k).map(|i| [fraction(i), 0.])
        .chain((0..k).map(|i| [1., fraction(i)]))
        .chain((0..k).map(|i| [1. - fraction(i), 1.]))
        .chain((0..k).map(|i| [0., 1. - fraction(i)]))
        .collect()
}

fn compare(name: &str, boundary: &[[f64; 2]], us: &[f64], vs: &[f64], axis: Option<usize>) {
    let Some(quad) = grid::quad(boundary) else {
        print(name, [0.]);
        return;
    };
    let mut row = vec![1.];
    for d in 0..2 {
        if let Some(lines) = grid::aligned_lines(boundary, &quad, d) {
            row.push(lines.len() as f64);
            row.extend(lines);
        } else {
            row.push(-1.);
        }
    }
    let result = match axis {
        Some(d) => grid::strip(boundary, &quad, d).map(|triangles| (Vec::new(), triangles)),
        None => grid::structured(boundary, &quad, us, vs),
    };
    if let Some((extra, triangles)) = result {
        row.push(extra.len() as f64);
        row.extend(extra.into_iter().flatten());
        row.extend(triangles.into_iter().flatten().map(f64::from));
    } else {
        row.push(-1.);
    }
    print(name, row);
}

fn print(name: &str, row: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in row {
        print!("\t{value:.17e}");
    }
    println!();
}
