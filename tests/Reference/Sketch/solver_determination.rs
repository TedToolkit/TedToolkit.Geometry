use solidcraft_sketch::{ConstraintKind, Sketch, solve};

fn point(sketch: &mut Sketch, x: f64, y: f64, fixed: bool) -> usize {
    let mut at = sketch.point(0).expect("native origin");
    at.x = x;
    at.y = y;
    let id = sketch.add_point(at, None).expect("fixture point");
    sketch.points[id].fixed = fixed;
    id
}

fn add(sketch: &mut Sketch, constraint: ConstraintKind) {
    sketch.add_constraint(constraint, None).expect("fixture constraint");
}

fn observe(name: &str, mut sketch: Sketch) -> String {
    let report = solve(&mut sketch);
    assert!(report.ok(), "{name}: {report:?}");
    let flags = |values: &[bool]| values.iter().map(bool::to_string).collect::<Vec<_>>().join(",");
    format!(
        r#"{{"name":"{name}","degreesOfFreedom":{},"points":[{}],"curves":[{}]}}"#,
        report.dof, flags(&report.point_determined), flags(&report.curve_determined),
    )
}

fn exact_groups() -> String {
    let mut sketch = Sketch::new();
    let tied = point(&mut sketch, 2.0, 1.0, false);
    let locked = point(&mut sketch, 4.0, 0.0, true);
    let horizontal = point(&mut sketch, 5.0, 0.0, false);
    let free = point(&mut sketch, 20.0, 3.0, false);
    sketch.add_line_pts(tied, locked, None).expect("first segment");
    sketch.add_line_pts(locked, horizontal, None).expect("second segment");
    let center = sketch.point(0).unwrap();
    let a = sketch.add_circle(center, 2.0, Some(0), None).expect("first circle");
    let b = sketch.add_circle(center, 3.0, Some(0), None).expect("second circle");
    let c = sketch.add_circle(sketch.point(free).unwrap(), 4.0, Some(free), None).expect("third circle");
    sketch.add_circle(center, 4.0, Some(0), None).expect("fourth circle");
    add(&mut sketch, ConstraintKind::Coincident { p: 0, q: tied });
    add(&mut sketch, ConstraintKind::HorizontalPoints { p: 0, q: horizontal });
    add(&mut sketch, ConstraintKind::Equal { a, b });
    add(&mut sketch, ConstraintKind::Radius { c: a, value: 5.0 });
    add(&mut sketch, ConstraintKind::Radius { c, value: 4.0 });
    observe("exact-point-and-radius-groups", sketch)
}

fn coupled_variables() -> String {
    let mut sketch = Sketch::new();
    let p = point(&mut sketch, 8.0, 2.0, false);
    let q = point(&mut sketch, 5.0, 0.0, false);
    let a = point(&mut sketch, 10.0, 0.0, false);
    let b = point(&mut sketch, 13.0, 4.0, false);
    let line = sketch.add_line_pts(a, b, None).expect("floating segment");
    sketch.add_line_pts(0, q, None).expect("anchored segment");
    add(&mut sketch, ConstraintKind::DistanceX { p: 0, q: p, value: 8.0 });
    add(&mut sketch, ConstraintKind::DistanceX { p: 0, q, value: 5.0 });
    add(&mut sketch, ConstraintKind::HorizontalPoints { p: 0, q });
    add(&mut sketch, ConstraintKind::Length { l: line, value: 5.0 });
    observe("independent-partial-and-floating-variables", sketch)
}

fn coupled_radius() -> String {
    let mut sketch = Sketch::new();
    let p = point(&mut sketch, 0.0, 5.0, true);
    let center = sketch.point(0).unwrap();
    let c = sketch.add_circle(center, 2.0, Some(0), None).expect("attached circle");
    sketch.add_circle(center, 3.0, Some(0), None).expect("free radius");
    add(&mut sketch, ConstraintKind::PointOnCurve { p, c });
    observe("a-fixed-point-determines-a-circle-radius", sketch)
}

fn half_circle() -> String {
    let mut sketch = Sketch::new();
    let c = point(&mut sketch, 0.0, 0.0, false);
    let a = point(&mut sketch, 10.0, 0.0, true);
    let b = point(&mut sketch, -10.0, 0.0, true);
    let arc = sketch.add_arc(sketch.point(c).unwrap(), sketch.point(a).unwrap(), sketch.point(b).unwrap(),
        [Some(c), Some(a), Some(b)], None).expect("half circle");
    add(&mut sketch, ConstraintKind::Radius { c: arc, value: 10.0 });
    observe("lifted-rank-determines-a-half-circle", sketch)
}

fn distance_turning_point(name: &str, x: f64, y: f64) -> String {
    let mut sketch = Sketch::new();
    let r0 = point(&mut sketch, x, -5.0, false);
    let r1 = point(&mut sketch, x, 5.0, false);
    let q = point(&mut sketch, x, y, false);
    let h0 = point(&mut sketch, 0.0, 0.0, false);
    let h1 = point(&mut sketch, 20.0, 0.0, false);
    let t = point(&mut sketch, x + 4.0, 0.0, false);
    let r = sketch.add_line_pts(r0, r1, None).expect("vertical line");
    let h = sketch.add_line_pts(h0, h1, None).expect("horizontal line");
    add(&mut sketch, ConstraintKind::Coincident { p: h0, q: 0 });
    add(&mut sketch, ConstraintKind::Horizontal { l: h });
    add(&mut sketch, ConstraintKind::Vertical { l: r });
    add(&mut sketch, ConstraintKind::PointOnCurve { p: q, c: r });
    add(&mut sketch, ConstraintKind::Distance { p: 0, q, value: 10.0 });
    add(&mut sketch, ConstraintKind::PointOnCurve { p: t, c: h });
    add(&mut sketch, ConstraintKind::PointLineDistance { p: t, l: r, value: 4.0 });
    observe(name, sketch)
}

fn main() {
    println!("[{},{},{},{},{},{}]", exact_groups(), coupled_variables(), coupled_radius(), half_circle(),
        distance_turning_point("point-free-at-a-distance-turning-point", 10.0, 0.0),
        distance_turning_point("point-free-away-from-a-distance-turning-point", 8.0, 6.0));
}
