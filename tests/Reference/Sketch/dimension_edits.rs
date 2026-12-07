use solidcraft_sketch::{ConstraintKind, Sketch, measure_dimension, solve, solve_after_value_edit};

fn point(sketch: &mut Sketch, x: f64, y: f64, fixed: bool) -> usize {
    let mut at = sketch.point(0).expect("native origin");
    at.x = x;
    at.y = y;
    let id = sketch.add_point(at, None).expect("fixture point");
    sketch.points[id].fixed = fixed;
    id
}

fn add(sketch: &mut Sketch, constraint: ConstraintKind) -> usize {
    let id = sketch.add_constraint(constraint, None).expect("fixture constraint");
    sketch.constraints.iter().position(|constraint| constraint.id == id).expect("constraint index")
}

fn edit(sketch: &mut Sketch, changes: &[(usize, f64)], points: &[usize], circles: &[usize]) -> String {
    let old = sketch.driving_values();
    for &(index, value) in changes {
        sketch.constraints[index].kind.set_value(value);
    }

    let direct_succeeded = solve(&mut sketch.clone()).ok();
    let report = solve_after_value_edit(sketch, &old);
    let positions: Vec<_> = points.iter().map(|&id| {
        let at = sketch.point(id).expect("point survives solve");
        format!("[{},{}]", at.x, at.y)
    }).collect();
    let radii: Vec<_> = circles.iter().map(|&id| {
        measure_dimension(sketch, &ConstraintKind::Radius { c: id, value: 0.0 }).unwrap().to_string()
    }).collect();
    format!(
        r#"{{"kept":{},"folded":{},"directSucceeded":{},"points":[{}],"radii":[{}]}}"#,
        report.ok() && report.folded.is_empty(), !report.folded.is_empty(), direct_succeeded, positions.join(","), radii.join(","),
    )
}

fn axis_edits() -> String {
    let mut sketch = Sketch::new();
    let p = point(&mut sketch, -10.0, -5.0, false);
    let dx = add(&mut sketch, ConstraintKind::DistanceX { p: 0, q: p, value: 10.0 });
    let dy = add(&mut sketch, ConstraintKind::DistanceY { p: 0, q: p, value: 5.0 });
    let steps: Vec<_> = [(dy, 0.0), (dy, 5.0), (dx, 0.0), (dx, 4.0)].into_iter()
        .map(|change| edit(&mut sketch, &[change], &[p], &[])).collect();
    format!(r#"{{"name":"axis-distances-through-zero","steps":[{}]}}"#, steps.join(","))
}

fn aligned_edit(vertical: bool) -> String {
    let mut sketch = Sketch::new();
    let (x, y) = if vertical { (0.0, -5.0) } else { (-5.0, 0.0) };
    let p = point(&mut sketch, x, y, false);
    let kind = if vertical { ConstraintKind::VerticalPoints { p: 0, q: p } }
        else { ConstraintKind::HorizontalPoints { p: 0, q: p } };
    add(&mut sketch, kind);
    let distance = add(&mut sketch, ConstraintKind::Distance { p: 0, q: p, value: 5.0 });
    let at_zero = edit(&mut sketch, &[(distance, 0.0)], &[p], &[]);
    let opened = edit(&mut sketch, &[(distance, 5.0)], &[p], &[]);
    let axis = if vertical { "vertical" } else { "horizontal" };
    format!(r#"{{"name":"aligned-{axis}-distance-through-zero","steps":[{at_zero},{opened}]}}"#)
}

fn rolled_back() -> String {
    let mut sketch = Sketch::new();
    let p = point(&mut sketch, 4.0, 0.0, true);
    let c = sketch.add_circle(sketch.point(0).unwrap(), 3.0, Some(0), None).expect("fixture circle");
    let distance = add(&mut sketch, ConstraintKind::Distance { p: 0, q: p, value: 4.0 });
    let radius = add(&mut sketch, ConstraintKind::Radius { c, value: 3.0 });
    let step = edit(&mut sketch, &[(distance, 5.0), (radius, 6.0)], &[p], &[c]);
    format!(r#"{{"name":"failed-edit-restores-an-independent-radius","steps":[{step}]}}"#)
}

fn nested_fold() -> String {
    use solidcraft_sketch::TwoCircles;
    let mut sketch = Sketch::new();
    let other = point(&mut sketch, 3.0, 0.0, true);
    let a = sketch.add_circle(sketch.point(0).unwrap(), 10.0, Some(0), None).expect("outer circle");
    let b = sketch.add_circle(sketch.point(other).unwrap(), 4.0, Some(other), None).expect("inner circle");
    let first = add(&mut sketch, ConstraintKind::Radius { c: a, value: 10.0 });
    let second = add(&mut sketch, ConstraintKind::Radius { c: b, value: 4.0 });
    add(&mut sketch, ConstraintKind::CircleCircleDistance { a, b, value: 3.0, circles: TwoCircles::Nested });
    let step = edit(&mut sketch, &[(first, 4.0), (second, 10.0)], &[other], &[a, b]);
    format!(r#"{{"name":"a-nested-edit-would-reverse-the-radii","steps":[{step}]}}"#)
}

fn round_gap_edit(side: f64, name: &str) -> String {
    use solidcraft_sketch::TwoCircles;
    let mut sketch = Sketch::new();
    let moving = point(&mut sketch, 4.0, 3.0 * side, false);
    let anchor = point(&mut sketch, 8.0, 0.0, true);
    let a = sketch.add_circle(sketch.point(0).unwrap(), 2.0, Some(0), None).unwrap();
    let b = sketch.add_circle(sketch.point(moving).unwrap(), 1.0, Some(moving), None).unwrap();
    sketch.curves[a].fixed = true;
    add(&mut sketch, ConstraintKind::Radius { c: b, value: 1.0 });
    add(&mut sketch, ConstraintKind::Distance { p: moving, q: anchor, value: 5.0 });
    let gap = add(&mut sketch, ConstraintKind::CircleCircleDistance { a, b, value: 2.0, circles: TwoCircles::Apart });
    assert!(solve(&mut sketch).ok());
    let changed = edit(&mut sketch, &[(gap, 3.0)], &[moving], &[a, b]);
    let impossible = edit(&mut sketch, &[(gap, 12.0)], &[moving], &[a, b]);
    format!(r#"{{"name":"{name}","steps":[{changed},{impossible}]}}"#)
}

fn linkage_edit() -> String {
    // The linkage from continuation_tests.rs, an_edit_continuation_cannot_reach_is_solved_in_steps.
    let mut sketch = Sketch::new();
    let points: Vec<_> = [(0.0, 0.0), (40.0, 0.0), (18.0, 30.0), (8.0, 55.0), (52.0, 48.0), (30.0, 80.0)]
        .into_iter().enumerate().map(|(index, (x, y))| point(&mut sketch, x, y, index == 0)).collect();
    let line = sketch.add_line_pts(points[0], points[1], None).expect("base segment");
    add(&mut sketch, ConstraintKind::Horizontal { l: line });
    let pairs = [(0, 1), (1, 2), (2, 0), (3, 4), (4, 5), (5, 3), (0, 3), (1, 4), (2, 5)];
    let mut changes = Vec::new();
    for ((a, b), value) in pairs.into_iter().zip([54.0, 59.0, 72.0, 31.0, 78.0, 76.0, 33.0, 61.0, 82.0]) {
        let (p, q) = (points[a], points[b]);
        let (a, b) = (sketch.point(p).unwrap(), sketch.point(q).unwrap());
        let old = (a.x - b.x).hypot(a.y - b.y);
        let id = add(&mut sketch, ConstraintKind::Distance { p, q, value: old });
        changes.push((id, value));
    }

    let step = edit(&mut sketch, &changes, &points, &[]);
    format!(r#"{{"name":"linkage-dimension-continuation","steps":[{step}]}}"#)
}

fn sweep_reversal() -> String {
    use std::f64::consts::FRAC_PI_2;
    let mut sketch = Sketch::new();
    let a = point(&mut sketch, 5.0, 0.0, true);
    let b = point(&mut sketch, 0.0, 5.0, false);
    let arc = sketch.add_arc(sketch.point(0).unwrap(), sketch.point(a).unwrap(), sketch.point(b).unwrap(),
        [Some(0), Some(a), Some(b)], None).expect("fixture arc");
    let sweep = add(&mut sketch, ConstraintKind::ArcSweep { c: arc, value: FRAC_PI_2 });
    let step = edit(&mut sketch, &[(sweep, -FRAC_PI_2)], &[0, a, b], &[]);
    format!(r#"{{"name":"signed-sweep-reverses-in-one-edit","steps":[{step}]}}"#)
}

fn connected_chain_edit() -> String {
    let mut sketch = Sketch::new();
    let mut points = vec![0];
    let mut changes = Vec::new();
    for index in 1..=24 {
        let a = *points.last().unwrap();
        let b = point(&mut sketch, 3.0 * index as f64, 0.0, false);
        let l = sketch.add_line_pts(a, b, None).unwrap();
        add(&mut sketch, ConstraintKind::Horizontal { l });
        let length = add(&mut sketch, ConstraintKind::Length { l, value: 3.0 });
        changes.push((length, 3.0 + 0.0625 * index as f64));
        points.push(b);
    }
    let step = edit(&mut sketch, &changes, &points, &[]);
    format!(r#"{{"name":"edit-every-length-in-a-connected-chain","steps":[{step}]}}"#)
}

fn main() {
    println!("[{},{},{},{},{},{},{},{},{},{}]", axis_edits(), aligned_edit(false), aligned_edit(true),
        rolled_back(), nested_fold(), linkage_edit(), sweep_reversal(), connected_chain_edit(),
        round_gap_edit(1.0, "edit-round-gap-on-positive-branch"),
        round_gap_edit(-1.0, "edit-round-gap-on-negative-branch"));
}
