use solidcraft_sketch::{ConstraintKind as Kind, Sketch, solve, solve_after_value_edit};

const LAYOUT: [(f64, f64); 6] = [(0., 0.), (40., 0.), (18., 30.), (8., 55.), (52., 48.), (30., 80.)];
const PAIRS: [(usize, usize); 9] = [(0, 1), (1, 2), (2, 0), (3, 4), (4, 5), (5, 3), (0, 3), (1, 4), (2, 5)];

fn point(sketch: &mut Sketch, x: f64, y: f64, fixed: bool) -> usize {
    let mut p = sketch.point(0).unwrap();
    (p.x, p.y) = (x, y);
    let index = sketch.add_point(p, None).unwrap();
    sketch.points[index].fixed = fixed;
    index
}

fn observe(name: &str, sketch: &Sketch, succeeded: bool, kept: bool, unchanged: bool, dof: usize, points: &[usize]) -> String {
    let points: Vec<_> = points.iter().map(|&index| {
        let p = sketch.point(index).unwrap();
        format!("[{},{}]", p.x, p.y)
    }).collect();
    format!(r#"{{"name":"{name}","succeeded":{succeeded},"kept":{kept},"unchanged":{unchanged},"degrees":{dof},"points":[{}]}}"#, points.join(","))
}

fn distance(sketch: &Sketch, first: usize, second: usize) -> f64 {
    let a = sketch.point(first).unwrap();
    let b = sketch.point(second).unwrap();
    (a.x - b.x).hypot(a.y - b.y)
}

fn linkage(count: usize, large_edit: bool) -> String {
    let mut sketch = Sketch::new();
    let mut previous = Vec::new();
    for frame in 0..count {
        let points: Vec<_> = LAYOUT.iter().enumerate().map(|(index, &(x, y))| point(&mut sketch, x + 60. * frame as f64, y, frame == 0 && index == 0)).collect();
        let line = sketch.add_line_pts(points[0], points[1], None).unwrap();
        sketch.add_constraint(Kind::Horizontal { l: line }, None).unwrap();
        if frame != 0 {
            for (p, q) in [(previous[1], points[0]), (previous[4], points[3])] {
                let value = distance(&sketch, p, q);
                sketch.add_constraint(Kind::Distance { p, q, value }, None).unwrap();
            }
        }
        for (a, b) in PAIRS {
            let (p, q) = (points[a], points[b]);
            let value = distance(&sketch, p, q);
            sketch.add_constraint(Kind::Distance { p, q, value }, None).unwrap();
        }
        previous = points;
    }

    assert!(solve(&mut sketch.clone()).ok());
    let before = sketch.points.clone();
    let old = sketch.driving_values();
    let first = sketch.constraints.len() - PAIRS.len();
    let large = [54., 59., 72., 31., 78., 76., 33., 61., 82.];
    for (index, constraint) in sketch.constraints[first..].iter_mut().enumerate() {
        let value = if large_edit { large[index] } else { constraint.kind.value().unwrap() * 1.02 };
        constraint.kind.set_value(value);
    }

    let report = solve_after_value_edit(&mut sketch, &old);
    let unchanged = sketch.points == before;
    let name = if large_edit { "bounded-large-edit-20".to_string() } else { format!("small-edit-{count}") };
    observe(&name, &sketch, report.ok(), report.keeps_orientation(), unchanged, report.dof, &previous)
}

fn pattern() -> String {
    let mut sketch = Sketch::new();
    let seed = point(&mut sketch, 5., 2., false);
    let mut sampled = vec![seed];
    for index in 1..500 {
        let fixed = index == 499;
        let dx = 2. * index as f64;
        let copy = point(&mut sketch, dx + if fixed { 8. } else { 5. }, if fixed { 4. } else { 2. }, fixed);
        let mut offset = sketch.point(0).unwrap();
        offset.x = dx;
        sketch.add_constraint(Kind::PatternPoint { p: seed, q: copy, center: None, angle: 0., offset, directions: [None, None] }, None).unwrap();
        if index == 1 || fixed { sampled.push(copy); }
    }
    let before = sketch.points.clone();
    let report = solve(&mut sketch);
    observe("500-pattern-slots-with-a-movable-seed", &sketch, report.ok(), report.keeps_orientation(), sketch.points == before, report.dof, &sampled)
}

fn main() {
    println!("[{},{},{},{}]", linkage(20, true), linkage(40, false), linkage(80, false), pattern());
}
