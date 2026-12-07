#[allow(dead_code)]
#[path = "../../../externals/solidcraft/crates/sketch/src/linalg.rs"]
mod linalg;
#[allow(dead_code)]
#[path = "../../../externals/solidcraft/crates/sketch/src/sparse.rs"]
mod sparse;

use solidcraft_sketch::{ConstraintKind as Kind, Sketch, solve};

const WIDTH: usize = 66;
const DAMPING: f64 = 1e-3;

fn normal(name: &str, strong: f64, weak: f64) -> String {
    let mut normal = linalg::Mat::zeros(WIDTH, WIDTH);
    normal.set(0, 0, strong * strong);
    normal.set(0, 1, strong * strong);
    normal.set(1, 0, strong * strong);
    normal.set(1, 1, strong * strong + weak * weak);
    let mut right = vec![0.; WIDTH];
    right[1] = -16. * weak;
    for i in 2..WIDTH { normal.set(i, i, 1.); }
    let shift = vec![DAMPING; WIDTH];
    let groups = [vec![0, 1]];
    let pattern = sparse::Pattern::new(WIDTH, &groups);
    let mut stored = sparse::Normal::new(WIDTH, &groups);
    for row in 0..WIDTH {
        for column in 0..WIDTH {
            if let Some(slot) = stored.slot(row, column) { stored.vals[slot] = normal.get(row, column); }
        }
    }
    let slots = pattern.bind(&stored);
    let factored = pattern.solve_bound(&stored, &slots, &shift, &right, &|| false).is_some();
    for (index, shift) in shift.into_iter().enumerate() { normal.add(index, index, shift); }
    let result = linalg::solve(normal, right);
    let some = result.is_some();
    let step = result.map(|x| format!("{},{}", x[0], x[1])).unwrap_or_default();
    format!(r#"{{"name":"{name}","factored":{factored},"succeeded":{some},"values":[{step}]}}"#)
}

fn point(sketch: &mut Sketch, x: f64, y: f64, fixed: bool) -> usize {
    let mut at = sketch.point(0).unwrap();
    (at.x, at.y) = (x, y);
    let index = sketch.add_point(at, None).unwrap();
    sketch.points[index].fixed = fixed;
    index
}

fn geometry(conflict: bool) -> String {
    let mut sketch = Sketch::new();
    let below = point(&mut sketch, 0., -2., true);
    let above = point(&mut sketch, 0., 2., true);
    let copy = point(&mut sketch, 10_000., 0., true);
    let start = point(&mut sketch, 0., 0., false);
    let end = point(&mut sketch, 0.0001, 0., false);
    let rail = sketch.add_line_pts(start, end, None).unwrap();
    let mut direction = sketch.point(0).unwrap();
    direction.x = 10_000.;
    sketch.add_constraint(Kind::PatternPoint { p: 0, q: copy, center: None, angle: 0., offset: sketch.point(0).unwrap(),
        directions: [Some((rail, direction)), None] }, None).unwrap();
    for _ in 0..128 {
        sketch.add_constraint(Kind::DistanceX { p: start, q: end, value: 0.0001 }, None).unwrap();
    }
    for _ in 0..4 {
        sketch.add_constraint(Kind::DistanceY { p: below, q: start, value: 3. }, None).unwrap();
        if conflict { sketch.add_constraint(Kind::DistanceY { p: above, q: start, value: 3. }, None).unwrap(); }
    }
    let before = sketch.points.clone();
    let report = solve(&mut sketch);
    let name = if conflict { "conflicting-short-rail" } else { "translate-a-short-pattern-rail" };
    let succeeded = report.ok();
    let unchanged = sketch.points == before;
    let a = sketch.point(start).unwrap();
    let b = sketch.point(end).unwrap();
    format!(r#"{{"name":"{name}","succeeded":{succeeded},"unchanged":{unchanged},"values":[{},{},{}]}}"#, a.y, b.y, b.x - a.x)
}

fn main() {
    println!("[{},{},{},{},{}]", normal("dense-pivot-recovers-weak-direction", 1e9, 16.),
        normal("a-truly-singular-normal-is-refused", 1e9, 0.), normal("the-next-well-scaled-step-stays-sparse", 2., 16.),
        geometry(false), geometry(true));
}
