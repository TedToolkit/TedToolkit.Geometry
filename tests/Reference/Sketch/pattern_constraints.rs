use solidcraft_sketch::{
    ConstraintKind as Kind, PatternAlignment, PatternDistance, Sketch, SketchPattern, SketchPatternKind,
    SketchPatternRow, measure_dimension, solve, solve_after_value_edit,
};

macro_rules! at {
    ($sketch:expr, $x:expr, $y:expr) => {{
        let mut point = $sketch.point(0).unwrap();
        (point.x, point.y) = ($x, $y);
        point
    }};
}

fn fix(sketch: &mut Sketch, p: usize) {
    sketch.add_constraint(Kind::Fix { p }, None).unwrap();
}

fn build(sketch: &mut Sketch, seed: String, kind: SketchPatternKind) {
    let id = sketch.fresh("pat").unwrap();
    sketch.patterns.push(SketchPattern {
        id, entities: vec![seed], kind: kind.clone(), count_expression: None, instances: vec![], expressions: Default::default(),
    });
    sketch.update_pattern(0, kind).unwrap();
}

fn owned_points(sketch: &Sketch) -> Vec<usize> {
    sketch.patterns[0].instances.iter().map(|instance| sketch.resolve_point(&instance.points[0].1).unwrap()).collect()
}

fn observation(name: &str, sketch: &Sketch, succeeded: bool, points: &[usize], count: usize, radius: f64) -> String {
    let points: Vec<_> = points.iter().map(|&index| {
        let point = sketch.point(index).unwrap();
        format!("[{},{}]", point.x, point.y)
    }).collect();
    format!(r#"{{"name":"{name}","succeeded":{succeeded},"points":[{}],"count":{count},"radius":{radius}}}"#, points.join(","))
}

fn circular(name: &str, count: usize, angle: f64, alignment: PatternAlignment, reversed: bool, sample_ends: bool) -> String {
    let mut sketch = Sketch::new();
    let center = sketch.add_point(at!(sketch, 1., 2.), None).unwrap();
    let seed = sketch.add_point(at!(sketch, 4., 2.), None).unwrap();
    fix(&mut sketch, center);
    fix(&mut sketch, seed);
    let center = sketch.points[center].id.clone();
    let seed = sketch.points[seed].id.clone();
    build(&mut sketch, seed, SketchPatternKind::Circular { center, count, angle, alignment, reversed });
    let mut points = owned_points(&sketch);
    let actual_count = points.len();
    if sample_ends {
        points = vec![points[0], *points.last().unwrap()];
    }
    let report = solve(&mut sketch);
    observation(name, &sketch, report.ok(), &points, actual_count, 0.)
}

fn live_rows() -> String {
    let mut sketch = Sketch::new();
    let end = sketch.add_point(at!(sketch, 3., 4.), None).unwrap();
    let axis = sketch.add_line_pts(0, end, None).unwrap();
    let seed = sketch.add_point(at!(sketch, 2., 1.), None).unwrap();
    fix(&mut sketch, end);
    fix(&mut sketch, seed);
    let kind = SketchPatternKind::Rectangular {
        dir: at!(sketch, 1., 0.), dir2: None, direction: Some(sketch.curves[axis].id.clone()), direction2: None,
        count: 2, spacing: 8., count2: 2, spacing2: 5., alignment: PatternAlignment::Right, alignment2: PatternAlignment::Right,
        reversed: false, reversed2: false, row: Default::default(), row2: Default::default(),
    };
    let seed = sketch.points[seed].id.clone();
    build(&mut sketch, seed, kind);
    let points = owned_points(&sketch);
    sketch.points[end].pos = at!(sketch, -4., 3.);
    let report = solve(&mut sketch);
    observation("perpendicular-rows-follow-a-rotating-line", &sketch, report.ok(), &points, points.len(), 0.)
}

fn evaluated_rows() -> String {
    let mut sketch = Sketch::new();
    let seed = sketch.add_circle(at!(sketch, 5., 5.), 3., None, None).unwrap();
    sketch.add_constraint(Kind::Radius { c: seed, value: 3. }, None).unwrap();
    let seed = sketch.curves[seed].id.clone();
    fix(&mut sketch, 1);
    let kind = SketchPatternKind::Rectangular {
        dir: at!(sketch, 0., 1.), dir2: Some(at!(sketch, 1., 0.)), direction: None, direction2: None,
        count: 5, spacing: 3., count2: 5, spacing2: 2., alignment: PatternAlignment::Center, alignment2: PatternAlignment::Center,
        reversed: true, reversed2: false,
        row: Box::new(SketchPatternRow {
            distance: PatternDistance::SpacingExtent, copy_at_end: true, offsets: vec![0., -3., 3., -5., 5.], ..Default::default()
        }),
        row2: Box::new(SketchPatternRow {
            distance: PatternDistance::CountList, offsets: vec![0., 2., -2., 6., -6.], ..Default::default()
        }),
    };
    build(&mut sketch, seed, kind);
    let points = owned_points(&sketch);
    let report = solve(&mut sketch);
    let last = sketch.curve_index(&sketch.patterns[0].instances.last().unwrap().curves[0]).unwrap();
    let radius = measure_dimension(&sketch, &Kind::Radius { c: last, value: 0. }).unwrap();
    observation("evaluated-rows-and-circle-radius", &sketch, report.ok(), &points, points.len(), radius)
}

fn driven_direction() -> String {
    let mut sketch = Sketch::new();
    let end = sketch.add_point(at!(sketch, 3., 4.), None).unwrap();
    let copy = sketch.add_point(at!(sketch, 0., 5.), None).unwrap();
    let axis = sketch.add_line_pts(0, end, None).unwrap();
    fix(&mut sketch, copy);
    sketch.add_constraint(Kind::Length { l: axis, value: 5. }, None).unwrap();
    let pattern = Kind::PatternPoint {
        p: 0, q: copy, center: None, angle: 0., offset: at!(sketch, 0., 0.), directions: [Some((axis, at!(sketch, 5., 0.))), None],
    };
    sketch.add_constraint(pattern, None).unwrap();
    let report = solve(&mut sketch);
    observation("fixed-copy-drives-a-live-direction", &sketch, report.ok(), &[end], 1, 0.)
}

fn driven_center() -> String {
    let mut sketch = Sketch::new();
    let copy = sketch.add_point(at!(sketch, 3., 1.), None).unwrap();
    let center = sketch.add_point(at!(sketch, 2., 0.), None).unwrap();
    fix(&mut sketch, copy);
    let pattern = Kind::PatternPoint {
        p: 0, q: copy, center: Some(center), angle: std::f64::consts::FRAC_PI_2,
        offset: at!(sketch, 0., 0.), directions: [None, None],
    };
    sketch.add_constraint(pattern, None).unwrap();
    let report = solve(&mut sketch);
    observation("fixed-copy-drives-the-center", &sketch, report.ok(), &[center], 1, 0.)
}

fn dimension_edit() -> String {
    let mut sketch = Sketch::new();
    let seed = sketch.add_point(at!(sketch, 4., 0.), None).unwrap();
    sketch.add_constraint(Kind::HorizontalPoints { p: 0, q: seed }, None).unwrap();
    let dimension = sketch.add_constraint(Kind::DistanceX { p: 0, q: seed, value: 4. }, None).unwrap();
    let seed_id = sketch.points[seed].id.clone();
    build(&mut sketch, seed_id, SketchPatternKind::Circular {
        center: "origin".into(), count: 2, angle: 90., alignment: PatternAlignment::Right, reversed: false,
    });
    let copy = owned_points(&sketch)[0];
    assert!(solve(&mut sketch).ok());
    let old = sketch.driving_values();
    sketch.constraints.iter_mut().find(|c| c.id == dimension).unwrap().kind.set_value(9.);
    let report = solve_after_value_edit(&mut sketch, &old);
    observation("seed-dimension-repositions-the-copy", &sketch, report.ok() && report.folded.is_empty(), &[seed, copy], 1, 0.)
}

fn impossible_pattern() -> String {
    let mut sketch = Sketch::new();
    let seed = sketch.add_point(at!(sketch, 1., 3.), None).unwrap();
    let copy = sketch.add_point(at!(sketch, 5., 3.), None).unwrap();
    fix(&mut sketch, seed);
    fix(&mut sketch, copy);
    sketch.add_constraint(Kind::PatternPoint {
        p: seed, q: copy, center: None, angle: 0., offset: at!(sketch, 5., 0.), directions: [None, None],
    }, None).unwrap();
    let report = solve(&mut sketch);
    observation("incompatible-fixed-pattern", &sketch, report.ok(), &[seed, copy], 1, 0.)
}

fn main() {
    let cases = [
        circular("full-turn-omits-duplicate", 4, 360., PatternAlignment::Right, false, false),
        circular("partial-centered-reversed", 5, 120., PatternAlignment::Center, true, false),
        circular("largest-fixed-seed-pattern", 500, 360., PatternAlignment::Right, false, true),
        live_rows(), evaluated_rows(), driven_direction(), driven_center(), dimension_edit(), impossible_pattern(),
    ];
    println!("[{}]", cases.join(","));
}
