use solidcraft_sketch::{ConstraintKind, Sketch, constraint_residual, determined_by};

type Address = (&'static str, usize);

fn point(sketch: &mut Sketch, x: f64, y: f64, fixed: bool) -> usize {
    let mut at = sketch.point(0).expect("native origin");
    at.x = x;
    at.y = y;
    let index = sketch.add_point(at, None).expect("fixture point");
    sketch.points[index].fixed = fixed;
    index
}

fn add(sketch: &mut Sketch, constraint: ConstraintKind) {
    sketch.add_constraint(constraint, None).expect("valid fixture constraint");
}

fn observe(name: &str, sketch: &Sketch, owners: &[Address], index: usize) -> String {
    assert_eq!(owners.len(), sketch.constraints.len(), "fixture owners match the native rows");
    let residual = constraint_residual(sketch, index).map_or("null".to_owned(), |value| value.to_string());
    let supports: Vec<_> = determined_by(sketch, index).into_iter().map(|owner| {
        let (family, index) = owners[owner];
        format!(r#"{{"family":"{family}","index":{index}}}"#)
    }).collect();
    format!(r#"{{"name":"{name}","residual":{residual},"determining":[{}]}}"#, supports.join(","))
}

fn ordered_dependencies() -> [String; 2] {
    let mut sketch = Sketch::new();
    let q = point(&mut sketch, 4.0, 0.0, false);
    let l = sketch.add_line_pts(0, q, None).expect("fixture segment");
    add(&mut sketch, ConstraintKind::Horizontal { l });
    add(&mut sketch, ConstraintKind::HorizontalPoints { p: 0, q });
    let owners = [("Segment", 0), ("Point", 0)];
    [
        observe("earlier-constraint-has-later-support", &sketch, &owners, 0),
        observe("later-constraint-has-earlier-support", &sketch, &owners, 1),
    ]
}

fn multiple_contributors() -> String {
    let mut sketch = Sketch::new();
    let p = point(&mut sketch, 0.0, 0.0, false);
    let q = point(&mut sketch, 0.0, 0.0, false);
    for (p, q) in [(0, p), (p, q), (q, 0)] {
        add(&mut sketch, ConstraintKind::Coincident { p, q });
    }
    observe("coincidence-chain", &sketch, &[("Point", 0), ("Point", 1), ("Point", 2)], 2)
}

fn partial_multirow() -> String {
    let mut sketch = Sketch::new();
    let q = point(&mut sketch, 3.0, 4.0, false);
    add(&mut sketch, ConstraintKind::HorizontalPoints { p: 0, q });
    add(&mut sketch, ConstraintKind::Coincident { p: 0, q });
    observe("unsolved-coincidence-with-a-free-row", &sketch, &[("Point", 0), ("Point", 1)], 1)
}

fn conflicting_scalar_rows() -> String {
    let mut sketch = Sketch::new();
    let center = sketch.point(0).expect("center");
    let c = sketch.add_circle(center, 3.0, Some(0), None).expect("fixture circle");
    add(&mut sketch, ConstraintKind::Radius { c, value: 3.0 });
    add(&mut sketch, ConstraintKind::Diameter { c, value: 8.0 });
    observe("dependent-but-inconsistent-diameter", &sketch, &[("Circle", 0), ("Circle", 1)], 1)
}

fn lifted_half_circle() -> String {
    let mut sketch = Sketch::new();
    let c = point(&mut sketch, 0.0, 0.0, false);
    let a = point(&mut sketch, 10.0, 0.0, true);
    let b = point(&mut sketch, -10.0, 0.0, true);
    let arc = sketch.add_arc(sketch.point(c).unwrap(), sketch.point(a).unwrap(), sketch.point(b).unwrap(),
        [Some(c), Some(a), Some(b)], None).expect("half circle");
    add(&mut sketch, ConstraintKind::Radius { c: arc, value: 10.0 });
    add(&mut sketch, ConstraintKind::HorizontalPoints { p: c, q: a });
    observe("alignment-of-a-sized-half-circle", &sketch, &[("Arc", 0), ("Point", 0)], 1)
}

fn false_touch() -> String {
    let mut sketch = Sketch::new();
    let a = point(&mut sketch, -4.0, 0.0, true);
    let center = point(&mut sketch, 0.0, 4.0, true);
    let line = sketch.add_line_pts(a, 0, None).expect("line");
    let circle = sketch.add_circle(sketch.point(center).unwrap(), 3.0, Some(center), None).expect("circle");
    sketch.curves[circle].fixed = true;
    add(&mut sketch, ConstraintKind::PointOnCurve { p: 0, c: circle });
    add(&mut sketch, ConstraintKind::Tangent { a: line, b: circle });
    observe("false-tangent-contact", &sketch, &[("PointCurve", 0), ("CurvePair", 0)], 1)
}

fn bounded_analysis() -> String {
    let mut sketch = Sketch::new();
    let mut owners = Vec::new();
    let mut previous = 0;
    for index in 0..201 {
        let q = point(&mut sketch, 0.0, 0.0, false);
        add(&mut sketch, ConstraintKind::Coincident { p: previous, q });
        owners.push(("Point", index));
        previous = q;
    }
    add(&mut sketch, ConstraintKind::Coincident { p: previous, q: 0 });
    owners.push(("Point", 201));
    observe("oversized-component", &sketch, &owners, 201)
}

fn main() {
    let [first, second] = ordered_dependencies();
    let unknown = observe("unknown-constraint", &Sketch::new(), &[], 0);
    println!("[{first},{second},{},{},{},{},{},{},{unknown}]", multiple_contributors(), partial_multirow(),
        conflicting_scalar_rows(), lifted_half_circle(), false_touch(), bounded_analysis());
}
