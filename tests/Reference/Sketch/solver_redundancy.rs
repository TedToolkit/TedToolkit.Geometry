use solidcraft_sketch::{ConstraintKind, Sketch, solve};

type Owner = (String, &'static str, usize);

fn point(sketch: &mut Sketch, x: f64, y: f64, fixed: bool) -> usize {
    let mut at = sketch.point(0).expect("native origin");
    at.x = x;
    at.y = y;
    let id = sketch.add_point(at, None).expect("fixture point");
    sketch.points[id].fixed = fixed;
    id
}

fn add(sketch: &mut Sketch, owners: &mut Vec<Owner>, family: &'static str, index: usize, kind: ConstraintKind) {
    let id = sketch.add_constraint(kind, None).expect("valid constraint");
    assert!(!owners.iter().any(|(other, ..)| *other == id), "the fixture must keep distinct native constraints");
    owners.push((id, family, index));
}

fn observe(name: &str, mut sketch: Sketch, owners: Vec<Owner>) -> String {
    let report = solve(&mut sketch);
    assert!(report.ok(), "{name}: {report:?}");
    let redundant: Vec<_> = owners.into_iter().filter(|(id, ..)| report.redundant.contains(id))
        .map(|(_, family, index)| format!(r#"{{"family":"{family}","index":{index}}}"#)).collect();
    assert_eq!(redundant.len(), report.redundant.len(), "{name}: native ID not mapped");
    format!(r#"{{"name":"{name}","degreesOfFreedom":{},"redundant":[{}]}}"#, report.dof, redundant.join(","))
}

fn equality_loop() -> String {
    let mut sketch = Sketch::new();
    let p = point(&mut sketch, 0.0, 0.0, false);
    let q = point(&mut sketch, 0.0, 0.0, false);
    let mut owners = Vec::new();
    for (index, (p, q)) in [(0, p), (p, q), (q, 0)].into_iter().enumerate() {
        add(&mut sketch, &mut owners, "Point", index, ConstraintKind::Coincident { p, q });
    }
    observe("closing-equality-loop", sketch, owners)
}

fn ordered_horizontal(segment_first: bool) -> String {
    let mut sketch = Sketch::new();
    let q = point(&mut sketch, 4.0, 0.0, false);
    let l = sketch.add_line_pts(0, q, None).expect("fixture segment");
    let mut owners = Vec::new();
    let a = ("Segment", ConstraintKind::Horizontal { l });
    let b = ("Point", ConstraintKind::HorizontalPoints { p: 0, q });
    let (first, second) = if segment_first { (a, b) } else { (b, a) };
    add(&mut sketch, &mut owners, first.0, 0, first.1);
    add(&mut sketch, &mut owners, second.0, 0, second.1);
    observe(if segment_first { "segment-first" } else { "point-first" }, sketch, owners)
}

fn partial_multirow() -> String {
    let mut sketch = Sketch::new();
    let q = point(&mut sketch, 0.0, 0.0, false);
    let mut owners = Vec::new();
    add(&mut sketch, &mut owners, "Point", 0, ConstraintKind::HorizontalPoints { p: 0, q });
    add(&mut sketch, &mut owners, "Point", 1, ConstraintKind::Coincident { p: 0, q });
    add(&mut sketch, &mut owners, "Point", 2, ConstraintKind::VerticalPoints { p: 0, q });
    observe("one-row-of-coincidence-adds-rank", sketch, owners)
}

fn radius_rows() -> String {
    let mut sketch = Sketch::new();
    let center = sketch.point(0).unwrap();
    let a = sketch.add_circle(center, 3.0, Some(0), None).expect("first circle");
    let b = sketch.add_circle(center, 2.0, Some(0), None).expect("second circle");
    let mut owners = Vec::new();
    add(&mut sketch, &mut owners, "Circle", 0, ConstraintKind::Radius { c: a, value: 4.0 });
    add(&mut sketch, &mut owners, "Circle", 1, ConstraintKind::Diameter { c: a, value: 8.0 });
    add(&mut sketch, &mut owners, "Circle", 2, ConstraintKind::Equal { a, b });
    add(&mut sketch, &mut owners, "Circle", 3, ConstraintKind::Radius { c: b, value: 4.0 });
    observe("dependent-radius-and-diameter-rows", sketch, owners)
}

fn duplicate_length() -> String {
    let mut sketch = Sketch::new();
    let q = point(&mut sketch, 3.0, 4.0, false);
    let l = sketch.add_line_pts(0, q, None).expect("fixture segment");
    let mut owners = Vec::new();
    add(&mut sketch, &mut owners, "Point", 0, ConstraintKind::Distance { p: 0, q, value: 5.0 });
    add(&mut sketch, &mut owners, "Segment", 0, ConstraintKind::Length { l, value: 5.0 });
    observe("dependent-nonlinear-length-rows", sketch, owners)
}

fn lifted_arc() -> String {
    let mut sketch = Sketch::new();
    let c = point(&mut sketch, 0.0, 0.0, false);
    let a = point(&mut sketch, 10.0, 0.0, true);
    let b = point(&mut sketch, -10.0, 0.0, true);
    let arc = sketch.add_arc(sketch.point(c).unwrap(), sketch.point(a).unwrap(), sketch.point(b).unwrap(),
        [Some(c), Some(a), Some(b)], None).expect("fixture arc");
    let mut owners = Vec::new();
    add(&mut sketch, &mut owners, "Arc", 0, ConstraintKind::Radius { c: arc, value: 10.0 });
    add(&mut sketch, &mut owners, "Point", 0, ConstraintKind::HorizontalPoints { p: c, q: a });
    observe("half-circle-dimension-precedes-alignment", sketch, owners)
}

fn capped_group() -> String {
    let mut sketch = Sketch::new();
    let mut owners = Vec::new();
    let mut previous = 0;
    for index in 0..201 {
        let q = point(&mut sketch, 0.0, 0.0, false);
        add(&mut sketch, &mut owners, "Point", index, ConstraintKind::Coincident { p: previous, q });
        previous = q;
    }
    add(&mut sketch, &mut owners, "Point", 201, ConstraintKind::Coincident { p: previous, q: 0 });
    let q = point(&mut sketch, 4.0, 0.0, false);
    let l = sketch.add_line_pts(0, q, None).expect("independent segment");
    add(&mut sketch, &mut owners, "Point", 202, ConstraintKind::HorizontalPoints { p: 0, q });
    add(&mut sketch, &mut owners, "Segment", 0, ConstraintKind::Horizontal { l });
    observe("large-component-skips-only-its-own-redundancy", sketch, owners)
}

fn main() {
    println!("[{},{},{},{},{},{},{},{}]", equality_loop(), ordered_horizontal(false), ordered_horizontal(true),
        partial_multirow(), radius_rows(), duplicate_length(), lifted_arc(), capped_group());
}
