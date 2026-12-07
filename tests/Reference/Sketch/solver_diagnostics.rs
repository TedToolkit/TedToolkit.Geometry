use solidcraft_sketch::{ConstraintKind, Sketch, solve};

struct Owner {
    id: String,
    family: &'static str,
    index: usize,
}

fn point(sketch: &mut Sketch, x: f64, y: f64, fixed: bool) -> usize {
    let mut at = sketch.point(0).expect("native origin");
    at.x = x;
    at.y = y;
    let index = sketch.add_point(at, None).expect("valid fixture point");
    sketch.points[index].fixed = fixed;
    index
}

fn add(sketch: &mut Sketch, owners: &mut Vec<Owner>, family: &'static str, index: usize, kind: ConstraintKind) {
    let id = sketch.add_constraint(kind, None).expect("valid fixture constraint");
    owners.push(Owner { id, family, index });
}

fn observe(name: &str, mut sketch: Sketch, owners: Vec<Owner>) -> String {
    let before = sketch.points.clone();
    let report = solve(&mut sketch);
    let failing: Vec<_> = owners.into_iter().filter(|owner| report.failing.contains(&owner.id)).map(|owner| {
        format!(r#"{{"family":"{}","index":{}}}"#, owner.family, owner.index)
    }).collect();
    assert_eq!(report.failing.len(), failing.len(), "every reported native ID must have an address");
    format!(
        r#"{{"name":"{name}","succeeded":{},"originalPoints":{},"failing":[{}]}}"#,
        report.ok(), sketch.points == before, failing.join(","),
    )
}

fn disconnected_residuals() -> String {
    let mut sketch = Sketch::new();
    let good = point(&mut sketch, 3.0, 1.0, false);
    let bad = point(&mut sketch, 3.0, 2.0, false);
    let anchor = point(&mut sketch, 10.0, 0.0, true);
    let line_start = point(&mut sketch, 0.0, 10.0, true);
    let line_end = point(&mut sketch, 4.0, 10.0, true);
    let line = sketch.add_line_pts(line_start, line_end, None).expect("valid fixture line");
    let c = point(&mut sketch, 0.0, 20.0, true);
    let a = point(&mut sketch, 3.0, 20.0, true);
    let b = point(&mut sketch, 0.0, 23.0, true);
    let arc = sketch.add_arc(sketch.point(c).unwrap(), sketch.point(a).unwrap(), sketch.point(b).unwrap(),
        [Some(c), Some(a), Some(b)], None).expect("valid fixture arc");
    let mut owners = Vec::new();
    add(&mut sketch, &mut owners, "Point", 0, ConstraintKind::DistanceX { p: 0, q: good, value: 5.0 });
    add(&mut sketch, &mut owners, "Point", 1, ConstraintKind::DistanceX { p: 0, q: bad, value: 4.0 });
    add(&mut sketch, &mut owners, "Point", 2, ConstraintKind::DistanceX { p: anchor, q: bad, value: 3.0 });
    add(&mut sketch, &mut owners, "Segment", 0, ConstraintKind::Length { l: line, value: 5.0 });
    add(&mut sketch, &mut owners, "Arc", 0, ConstraintKind::Radius { c: arc, value: 4.0 });
    observe("failed-residuals-in-independent-components", sketch, owners)
}

fn point_path() -> String {
    let mut sketch = Sketch::new();
    let middle = point(&mut sketch, 5.0, 1.0, false);
    let fixed = point(&mut sketch, 10.0, 2.0, true);
    let leaf = point(&mut sketch, 7.0, 1.0, false);
    let mut owners = Vec::new();
    add(&mut sketch, &mut owners, "Point", 0, ConstraintKind::Coincident { p: 0, q: middle });
    add(&mut sketch, &mut owners, "Point", 1, ConstraintKind::Coincident { p: middle, q: fixed });
    add(&mut sketch, &mut owners, "Point", 2, ConstraintKind::Coincident { p: middle, q: leaf });
    observe("fixed-anchors-with-an-unrelated-equality-branch", sketch, owners)
}

fn radius_path() -> String {
    let mut sketch = Sketch::new();
    let center = sketch.point(0).expect("native origin");
    let a = sketch.add_circle(center, 3.0, Some(0), None).expect("first circle");
    let m = sketch.add_circle(center, 4.0, Some(0), None).expect("middle circle");
    let b = sketch.add_circle(center, 5.0, Some(0), None).expect("second circle");
    let d = sketch.add_circle(center, 2.0, Some(0), None).expect("dimensioned circle");
    for index in [a, b, d] { sketch.curves[index].fixed = true; }
    let mut owners = Vec::new();
    add(&mut sketch, &mut owners, "Circle", 0, ConstraintKind::Equal { a, b: m });
    add(&mut sketch, &mut owners, "Circle", 1, ConstraintKind::Equal { a: m, b });
    add(&mut sketch, &mut owners, "Circle", 2, ConstraintKind::Diameter { c: d, value: 6.0 });
    observe("radius-equality-path-and-locked-diameter", sketch, owners)
}

fn concentric() -> String {
    let mut sketch = Sketch::new();
    let c = point(&mut sketch, 5.0, 1.0, true);
    let a = sketch.add_circle(sketch.point(0).unwrap(), 2.0, Some(0), None).expect("first circle");
    let b = sketch.add_circle(sketch.point(c).unwrap(), 3.0, Some(c), None).expect("second circle");
    let mut owners = Vec::new();
    add(&mut sketch, &mut owners, "CurvePair", 0, ConstraintKind::Concentric { a, b });
    observe("concentric-with-incompatible-fixed-centers", sketch, owners)
}

fn collapsed_angle() -> String {
    let mut sketch = Sketch::new();
    let p = point(&mut sketch, 4.0, 0.0, false);
    let l = sketch.add_line_pts(0, p, None).expect("fixture line");
    let mut owners = Vec::new();
    add(&mut sketch, &mut owners, "Segment", 0, ConstraintKind::Length { l, value: 0.0 });
    add(&mut sketch, &mut owners, "Segment", 1, ConstraintKind::LineAngle { l, value: 0.0 });
    observe("angle-of-a-line-collapsed-by-its-length", sketch, owners)
}

fn collapsed_tangent() -> String {
    let mut sketch = Sketch::new();
    let p = point(&mut sketch, -4.0, 0.0, true);
    let q = point(&mut sketch, 4.0, 0.0, true);
    let locked_y = point(&mut sketch, 2.0, 1e-7, true);
    let center = point(&mut sketch, 1.0, 1e-7, false);
    let l = sketch.add_line_pts(p, q, None).expect("fixture line");
    let c = sketch.add_circle(sketch.point(center).unwrap(), 1e-7, Some(center), None).expect("fixture circle");
    let mut owners = Vec::new();
    add(&mut sketch, &mut owners, "Point", 0, ConstraintKind::HorizontalPoints { p: locked_y, q: center });
    add(&mut sketch, &mut owners, "Circle", 0, ConstraintKind::Radius { c, value: 1e-7 });
    add(&mut sketch, &mut owners, "CurvePair", 0, ConstraintKind::Tangent { a: l, b: c });
    observe("collapsed-round-tangency", sketch, owners)
}

fn multirow_owners() -> String {
    let mut sketch = Sketch::new();
    let a0 = point(&mut sketch, -4.0, 0.0, true);
    let a1 = point(&mut sketch, 4.0, 0.0, true);
    let b0 = point(&mut sketch, 1.0, -1.0, true);
    let b1 = point(&mut sketch, 3.0, -2.0, true);
    let p = point(&mut sketch, 1.0, 2.0, true);
    let q = point(&mut sketch, 4.0, 3.0, true);
    let a = sketch.add_line_pts(a0, a1, None).expect("reference line");
    let b = sketch.add_line_pts(b0, b1, None).expect("second line");
    let mut owners = Vec::new();
    add(&mut sketch, &mut owners, "SegmentRelation", 0, ConstraintKind::Collinear { a, b });
    add(&mut sketch, &mut owners, "PointCurve", 0, ConstraintKind::Symmetric { p, q, l: a });
    observe("multiple-residual-rows-have-one-owner", sketch, owners)
}

fn exact_and_nonlinear() -> String {
    let mut sketch = Sketch::new();
    let fixed = point(&mut sketch, 10.0, 2.0, true);
    let between = point(&mut sketch, 5.0, 1.0, false);
    let first = point(&mut sketch, 0.0, 10.0, true);
    let second = point(&mut sketch, 4.0, 10.0, true);
    let line = sketch.add_line_pts(first, second, None).expect("independent fixed line");
    let center = point(&mut sketch, 50.0, 10.0, true);
    let a = sketch.add_circle(sketch.point(center).unwrap(), 3.0, Some(center), None).unwrap();
    let b = sketch.add_circle(sketch.point(center).unwrap(), 5.0, Some(center), None).unwrap();
    for circle in [a, b] { sketch.curves[circle].fixed = true; }
    let low = point(&mut sketch, 0.0, 20.0, true);
    let high = point(&mut sketch, 10.0, 20.0, true);
    let free = point(&mut sketch, 3.0, 20.0, false);
    let mut owners = Vec::new();
    add(&mut sketch, &mut owners, "Point", 0, ConstraintKind::Coincident { p: 0, q: between });
    add(&mut sketch, &mut owners, "Point", 1, ConstraintKind::Coincident { p: between, q: fixed });
    add(&mut sketch, &mut owners, "Point", 2, ConstraintKind::DistanceX { p: low, q: free, value: 4.0 });
    add(&mut sketch, &mut owners, "Point", 3, ConstraintKind::DistanceX { p: high, q: free, value: 3.0 });
    add(&mut sketch, &mut owners, "Segment", 0, ConstraintKind::Length { l: line, value: 5.0 });
    add(&mut sketch, &mut owners, "Circle", 0, ConstraintKind::Equal { a, b });
    observe("exact-conflicts-with-independent-nonlinear-failures", sketch, owners)
}

fn main() {
    println!("[{},{},{},{},{},{},{},{}]", disconnected_residuals(), point_path(), radius_path(), concentric(),
        collapsed_angle(), collapsed_tangent(), multirow_owners(), exact_and_nonlinear());
}
