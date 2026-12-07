use solidcraft_sketch::{ConstraintKind as Kind, OffsetChain, Sketch, solve};

fn point(sketch: &mut Sketch, xy: (f64, f64), fixed: bool) -> usize {
    let mut position = sketch.point(0).unwrap();
    (position.x, position.y) = xy;
    let index = sketch.add_point(position, None).unwrap();
    sketch.points[index].fixed = fixed;
    index
}

fn line(sketch: &mut Sketch, a: usize, b: usize) -> usize {
    sketch.add_line_pts(a, b, None).unwrap()
}

fn arc(sketch: &mut Sketch, c: usize, a: usize, b: usize) -> usize {
    sketch.add_arc(sketch.point(c).unwrap(), sketch.point(a).unwrap(), sketch.point(b).unwrap(), [Some(c), Some(a), Some(b)], None).unwrap()
}

fn bind(sketch: &mut Sketch, sources: &[(usize, bool)], outputs: &[usize], distance: f64, closed: bool) {
    sketch.offsets.push(OffsetChain {
        sources: sources.iter().map(|&(i, forward)| (sketch.curves[i].id.clone(), forward)).collect(),
        outputs: outputs.iter().map(|&i| sketch.curves[i].id.clone()).collect(), distance, closed, topology: None,
    });
}

fn observe(name: &str, sketch: &Sketch, succeeded: bool, points: &[usize]) -> String {
    let points: Vec<_> = points.iter().map(|&index| {
        let position = sketch.point(index).unwrap();
        format!("[{},{}]", position.x, position.y)
    }).collect();
    format!(r#"{{"name":"{name}","succeeded":{succeeded},"points":[{}]}}"#, points.join(","))
}

fn miter() -> String {
    let mut sketch = Sketch::new();
    let a = point(&mut sketch, (10., 0.), true);
    let b = point(&mut sketch, (10., 8.), true);
    let x = point(&mut sketch, (0., 1.), false);
    let y = point(&mut sketch, (9., 1.), false);
    let z = point(&mut sketch, (9., 8.), false);
    let witness = point(&mut sketch, (9., 1.), false);
    let first = line(&mut sketch, 0, a);
    let second = line(&mut sketch, a, b);
    let left = line(&mut sketch, x, y);
    let right = line(&mut sketch, y, z);
    bind(&mut sketch, &[(first, true), (second, true)], &[left, right], 1., false);
    sketch.add_constraint(Kind::Coincident { p: y, q: witness }, None).unwrap();
    sketch.refresh_offsets().unwrap();
    assert!(solve(&mut sketch).ok());
    let output = sketch.curves[left].id.clone();
    sketch.add_constraint(Kind::OffsetDistance { output, value: 2., reverse: false }, None).unwrap();
    sketch.refresh_offsets().unwrap();
    let report = solve(&mut sketch);
    observe("joint-follows-a-distance-edit-and-carries-its-attachment", &sketch, report.ok(), &[x, y, z, witness])
}

fn mixed() -> String {
    let mut sketch = Sketch::new();
    let center = point(&mut sketch, (3., 0.), true);
    let at = point(&mut sketch, (5., 0.), true);
    let end = point(&mut sketch, (3., 2.), true);
    let a = point(&mut sketch, (0., 0.5), false);
    let joint = point(&mut sketch, (4.4, 0.5), false);
    let b = point(&mut sketch, (3., 1.5), false);
    let first = line(&mut sketch, 0, at);
    let second = arc(&mut sketch, center, at, end);
    let left = line(&mut sketch, a, joint);
    let right = arc(&mut sketch, center, joint, b);
    bind(&mut sketch, &[(first, true), (second, true)], &[left, right], 0.5, false);
    sketch.refresh_offsets().unwrap();
    let report = solve(&mut sketch);
    observe("segment-to-arc-uses-the-nearest-support-intersection", &sketch, report.ok(), &[a, joint, b])
}

fn tangent_arcs() -> String {
    let mut sketch = Sketch::new();
    let center2 = point(&mut sketch, (6., 0.), true);
    let start = point(&mut sketch, (0., -3.), true);
    let contact = point(&mut sketch, (3., 0.), true);
    let end = point(&mut sketch, (6., -3.), true);
    let a = point(&mut sketch, (0., -4.), false);
    let joint = point(&mut sketch, (3., -2.7), false);
    let b = point(&mut sketch, (6., -4.), false);
    let first = arc(&mut sketch, 0, start, contact);
    let second = arc(&mut sketch, center2, contact, end);
    let left = arc(&mut sketch, 0, a, joint);
    let right = arc(&mut sketch, center2, joint, b);
    bind(&mut sketch, &[(first, true), (second, true)], &[left, right], -1., false);
    sketch.refresh_offsets().unwrap();
    let report = solve(&mut sketch);
    observe("equidistant-arc-crossings-choose-the-shortened-branches", &sketch, report.ok(), &[a, joint, b])
}

fn rounded_joint() -> String {
    let mut sketch = Sketch::new();
    let middle = point(&mut sketch, (10., 0.), true);
    let end = point(&mut sketch, (10., 8.), true);
    let a = point(&mut sketch, (0., -1.), false);
    let b = point(&mut sketch, (10., -1.), false);
    let c = point(&mut sketch, (11., 0.), false);
    let d = point(&mut sketch, (11., 8.), false);
    let first = line(&mut sketch, 0, middle);
    let second = line(&mut sketch, middle, end);
    let left = line(&mut sketch, a, b);
    let right = line(&mut sketch, c, d);
    let round = arc(&mut sketch, middle, b, c);
    bind(&mut sketch, &[(first, true), (second, true)], &[left, right, round], -2., false);
    sketch.refresh_offsets().unwrap();
    let report = solve(&mut sketch);
    observe("a-bound-round-joins-the-two-offset-ends", &sketch, report.ok(), &[a, b, c, d])
}

fn closed(name: &str, vertices: &[(f64, f64)], before: f64, after: f64) -> String {
    let mut sketch = Sketch::new();
    let source: Vec<_> = vertices.iter().map(|&xy| point(&mut sketch, xy, true)).collect();
    let target: Vec<_> = vertices.iter().map(|&xy| point(&mut sketch, xy, false)).collect();
    let n = vertices.len();
    let mut inputs = Vec::new();
    let mut outputs = Vec::new();
    for i in 0..n {
        inputs.push((line(&mut sketch, source[i], source[(i + 1) % n]), true));
        outputs.push(line(&mut sketch, target[i], target[(i + 1) % n]));
    }
    bind(&mut sketch, &inputs, &outputs, before, true);
    sketch.refresh_offsets().unwrap();
    let saved = sketch.points.clone();
    sketch.offsets[0].distance = after;
    let success = match sketch.refresh_offsets() {
        Ok(()) => solve(&mut sketch).ok(),
        Err(error) => {
            assert!(error.to_string().contains("would cross"));
            assert_eq!(sketch.points, saved);
            false
        }
    };
    observe(name, &sketch, success, &target)
}

fn main() {
    let rectangle = closed("closed-chain-joins-across-the-seam", &[(0., 0.), (10., 0.), (10., 6.), (0., 6.)], 0.5, 1.);
    let neck = closed("crossing-inset-keeps-the-earlier-closed-chain", &[
        (0., 0.), (5., 0.), (5., 2.), (9., 2.), (9., 0.), (14., 0.), (14., 6.), (9., 6.), (9., 4.), (5., 4.), (5., 6.), (0., 6.),
    ], 0.5, 1.25);
    println!("[{},{},{},{},{},{}]", miter(), mixed(), tangent_arcs(), rounded_joint(), rectangle, neck);
}
