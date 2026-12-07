use solidcraft_sketch::{ConstraintKind, Sketch, measure_dimension, solve};

fn point(sketch: &mut Sketch, x: f64, y: f64, fixed: bool) -> usize {
    let mut at = sketch.point(0).expect("native origin");
    at.x = x;
    at.y = y;
    let index = sketch.add_point(at, None).expect("valid fixture point");
    sketch.points[index].fixed = fixed;
    index
}

fn add(sketch: &mut Sketch, constraint: ConstraintKind) {
    sketch.add_constraint(constraint, None).expect("valid fixture constraint");
}

fn point_error(sketch: &Sketch, index: usize, x: f64, y: f64) -> f64 {
    let at = sketch.point(index).expect("fixture point survives solve");
    (at.x - x).abs().max((at.y - y).abs())
}

fn radius(sketch: &Sketch, circle: usize) -> f64 {
    measure_dimension(sketch, &ConstraintKind::Radius { c: circle, value: 0.0 })
        .expect("fixture radius survives solve")
}

fn observe(
    name: &str,
    count: usize,
    mut sketch: Sketch,
    measure: impl FnOnce(&Sketch) -> f64,
) -> String {
    let report = solve(&mut sketch);
    let freedom = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let error = measure(&sketch);
    format!(r#"{{"name":"{name}","count":{count},"degreesOfFreedom":{freedom},"maxError":{error}}}"#)
}

fn axis_distances() -> String {
    const COUNT: usize = 150;
    let mut sketch = Sketch::new();
    let points: Vec<_> = (0..COUNT).map(|i| {
        let q = point(&mut sketch, 4.0, i as f64 + 1.0, false);
        add(&mut sketch, ConstraintKind::DistanceX { p: 0, q, value: 5.0 });
        q
    }).collect();
    observe("shared-fixed-anchor", COUNT, sketch, |sketch| {
        points.into_iter().enumerate().map(|(i, q)| point_error(sketch, q, 5.0, i as f64 + 1.0))
            .fold(0.0, f64::max)
    })
}

fn shared_radii() -> String {
    const COUNT: usize = 80;
    let mut sketch = Sketch::new();
    let center = sketch.point(0).expect("native origin");
    let witness = point(&mut sketch, 5.0, 0.0, true);
    let groups: Vec<_> = (0..COUNT).map(|_| {
        let a = sketch.add_circle(center, 2.0, Some(0), None).expect("first circle");
        let b = sketch.add_circle(center, 3.0, Some(0), None).expect("second circle");
        let q = point(&mut sketch, 3.0, 0.0, false);
        add(&mut sketch, ConstraintKind::Equal { a, b });
        add(&mut sketch, ConstraintKind::HorizontalPoints { p: 0, q });
        add(&mut sketch, ConstraintKind::PointOnCurve { p: witness, c: a });
        add(&mut sketch, ConstraintKind::PointOnCurve { p: q, c: b });
        (a, b, q)
    }).collect();
    observe("shared-free-radius", COUNT, sketch, |sketch| {
        groups.into_iter().map(|(a, b, q)| {
            (radius(sketch, a) - 5.0).abs().max((radius(sketch, b) - 5.0).abs())
                .max(point_error(sketch, q, 5.0, 0.0))
        }).fold(0.0, f64::max)
    })
}

fn canceled_coordinates() -> String {
    const COUNT: usize = 150;
    let mut sketch = Sketch::new();
    let p = point(&mut sketch, 0.0, 10.0, false);
    add(&mut sketch, ConstraintKind::VerticalPoints { p: 0, q: p });
    let points: Vec<_> = (0..COUNT).map(|_| {
        let q = point(&mut sketch, 4.0, 10.0, false);
        add(&mut sketch, ConstraintKind::HorizontalPoints { p, q });
        add(&mut sketch, ConstraintKind::Distance { p, q, value: 5.0 });
        q
    }).collect();
    observe("shared-alignment-cancels-in-the-distance", COUNT, sketch, |sketch| {
        points.into_iter().map(|q| point_error(sketch, q, 5.0, 10.0))
            .fold(point_error(sketch, p, 0.0, 10.0), f64::max)
    })
}

fn constant_rows() -> String {
    const COUNT: usize = 150;
    let mut sketch = Sketch::new();
    let x_anchor = point(&mut sketch, 5.0, 0.0, true);
    let points: Vec<_> = (0..COUNT).map(|_| {
        let q = point(&mut sketch, 5.0, 3.0, false);
        add(&mut sketch, ConstraintKind::VerticalPoints { p: x_anchor, q });
        add(&mut sketch, ConstraintKind::DistanceY { p: 0, q, value: 4.0 });
        // The preceding row binds the free Y coordinate. This row reads only the fixed X.
        add(&mut sketch, ConstraintKind::DistanceX { p: 0, q, value: 5.0 });
        q
    }).collect();
    observe("constant-row-unmeasured-coordinate", COUNT, sketch, |sketch| {
        points.into_iter().map(|q| point_error(sketch, q, 5.0, 4.0)).fold(0.0, f64::max)
    })
}

fn unread_circle_centers() -> String {
    const COUNT: usize = 80;
    let mut sketch = Sketch::new();
    let c = point(&mut sketch, 1.0, 2.0, false);
    let center = sketch.point(c).expect("free center");
    let radii: Vec<_> = (0..COUNT).flat_map(|_| {
        let a = sketch.add_circle(center, 2.0, Some(c), None).expect("first circle");
        let b = sketch.add_circle(center, 3.0, Some(c), None).expect("second circle");
        add(&mut sketch, ConstraintKind::Radius { c: b, value: 5.0 });
        add(&mut sketch, ConstraintKind::Equal { a, b });
        [a, b]
    }).collect();
    observe("radius-only-rows-ignore-the-center", COUNT, sketch, |sketch| {
        radii.into_iter().map(|a| (radius(sketch, a) - 5.0).abs())
            .fold(point_error(sketch, c, 1.0, 2.0), f64::max)
    })
}

fn rollback() -> String {
    let mut sketch = Sketch::new();
    let good = point(&mut sketch, 3.0, 1.0, false);
    let bad = point(&mut sketch, 3.0, 2.0, false);
    let fixed = point(&mut sketch, 10.0, 0.0, true);
    let center = sketch.point(0).expect("native origin");
    let circle = sketch.add_circle(center, 2.0, Some(0), None).expect("valid circle");
    add(&mut sketch, ConstraintKind::Radius { c: circle, value: 5.0 });
    add(&mut sketch, ConstraintKind::DistanceX { p: 0, q: good, value: 5.0 });
    add(&mut sketch, ConstraintKind::DistanceX { p: 0, q: bad, value: 4.0 });
    add(&mut sketch, ConstraintKind::DistanceX { p: fixed, q: bad, value: 3.0 });

    observe("component-conflict-rolls-back-all", 3, sketch, |sketch| {
        point_error(sketch, good, 3.0, 1.0).max(point_error(sketch, bad, 3.0, 2.0))
            .max((radius(sketch, circle) - 2.0).abs())
    })
}

fn main() {
    println!("[{},{},{},{},{},{}]", axis_distances(), shared_radii(), canceled_coordinates(), constant_rows(),
        unread_circle_centers(), rollback());
}
