use solidcraft_sketch::{ConstraintKind as Kind, CurveKind, PatternAlignment, Sketch, SketchPattern, SketchPatternKind, measure_dimension, solve};

macro_rules! at {
    ($sketch:expr, $x:expr, $y:expr) => {{
        let mut point = $sketch.point(0).unwrap();
        (point.x, point.y) = ($x, $y);
        point
    }};
}

fn make(sketch: &mut Sketch, entities: Vec<String>, kind: SketchPatternKind) {
    let id = sketch.fresh("pat").unwrap();
    sketch.patterns.push(SketchPattern {
        id, entities, kind: kind.clone(), count_expression: None, instances: vec![], expressions: Default::default(),
    });
    sketch.update_pattern(0, kind).unwrap();
    sketch.validate_patterns().unwrap();
}

fn observation(name: &str, sketch: &Sketch, succeeded: bool, points: &[usize], count: usize, retained: bool, replaced: bool, radius: f64) -> String {
    let points: Vec<_> = points.iter().map(|&index| {
        let point = sketch.point(index).unwrap();
        format!("[{},{}]", point.x, point.y)
    }).collect();
    format!(r#"{{"name":"{name}","succeeded":{succeeded},"points":[{}],"count":{count},"retained":{retained},"replaced":{replaced},"radius":{radius}}}"#, points.join(","))
}

fn resize() -> String {
    let mut sketch = Sketch::new();
    let seed = sketch.add_point(at!(sketch, 2., 3.), None).unwrap();
    sketch.points[seed].fixed = true;
    let witness = sketch.add_point(at!(sketch, 8., 6.), None).unwrap();
    let witness = sketch.points[witness].id.clone();
    let direction = at!(sketch, 1., 0.);
    let kind = |count2, spacing| SketchPatternKind::Rectangular {
        dir: direction, dir2: None, direction: None, direction2: None,
        count: 2, spacing, count2, spacing2: 7., alignment: PatternAlignment::Right, alignment2: PatternAlignment::Right,
        reversed: false, reversed2: false, row: Default::default(), row2: Default::default(),
    };
    let seed = sketch.points[seed].id.clone();
    make(&mut sketch, vec![seed], kind(2, 6.));
    let removed_id = sketch.patterns[0].instances[0].points[0].1.clone();
    let kept_id = sketch.patterns[0].instances[1].points[0].1.clone();
    let retired_point = sketch.resolve_point(&removed_id).unwrap();
    let retired_relation = sketch.add_constraint(Kind::VerticalPoints { p: retired_point, q: sketch.resolve_point(&sketch.patterns[0].entities[0]).unwrap() }, None).unwrap();
    let q = sketch.resolve_point(&witness).unwrap();
    let p = sketch.resolve_point(&kept_id).unwrap();
    sketch.add_constraint(Kind::VerticalPoints { p, q }, None).unwrap();
    sketch.add_constraint(Kind::DistanceY { p, q, value: 3. }, None).unwrap();
    assert!(solve(&mut sketch).ok());
    sketch.update_pattern(0, kind(1, 11.)).unwrap();
    assert_eq!(sketch.patterns[0].instances.len(), 1);
    assert!(sketch.resolve_point(&removed_id).is_none());
    assert!(sketch.constraints.iter().all(|constraint| constraint.id != retired_relation));
    assert!(solve(&mut sketch).ok());
    let q = sketch.resolve_point(&witness).unwrap();
    let before = sketch.point(q).unwrap();
    assert!((before.x - 13.).abs() < 1e-7);
    sketch.update_pattern(0, kind(2, 11.)).unwrap();
    let retained = sketch.patterns[0].instances[1].points[0].1 == kept_id;
    let replaced = sketch.patterns[0].instances[0].points[0].1 != removed_id;
    assert!(retained && replaced);
    let p = sketch.resolve_point(&kept_id).unwrap();
    let q = sketch.resolve_point(&witness).unwrap();
    let report = solve(&mut sketch);
    observation("resize-preserves-attached-instance", &sketch, report.ok(), &[p, q], sketch.patterns[0].instances.len(), retained, replaced, 0.)
}

fn shared_points() -> String {
    let mut sketch = Sketch::new();
    let center = sketch.point(0).unwrap();
    let a = sketch.add_point(at!(sketch, 3., 0.), None).unwrap();
    let b = sketch.add_point(at!(sketch, 0., 3.), None).unwrap();
    let end = sketch.add_point(at!(sketch, -3., 3.), None).unwrap();
    let standalone = sketch.add_point(at!(sketch, 7., 1.), None).unwrap();
    for point in [a, b, end, standalone] { sketch.points[point].fixed = true; }
    let arc = sketch.add_arc(center, at!(sketch, 3., 0.), at!(sketch, 0., 3.), [Some(0), Some(a), Some(b)], None).unwrap();
    let line = sketch.add_line_pts(b, end, None).unwrap();
    let circle = sketch.add_circle(center, 2., Some(0), None).unwrap();
    let entities = vec![sketch.curves[arc].id.clone(), sketch.curves[line].id.clone(), sketch.curves[circle].id.clone(), sketch.points[standalone].id.clone()];
    make(&mut sketch, entities, SketchPatternKind::Circular {
        center: "origin".into(), count: 2, angle: 90., alignment: PatternAlignment::Right, reversed: false,
    });
    sketch.curves[arc].reversed = true;
    sketch.add_constraint(Kind::Radius { c: circle, value: 4. }, None).unwrap();
    let report = solve(&mut sketch);
    let instance = &sketch.patterns[0].instances[0];
    let copy_arc = sketch.curve_index(&instance.curves[0]).unwrap();
    let copy_line = sketch.curve_index(&instance.curves[1]).unwrap();
    let copy_circle = sketch.curve_index(&instance.curves[2]).unwrap();
    let CurveKind::Arc { c, b, .. } = sketch.curves[copy_arc].kind else { panic!("arc copy") };
    let retained = sketch.curves[copy_line].kind.ends().unwrap().0 == b && matches!(sketch.curves[copy_circle].kind, CurveKind::Circle { c: other, .. } if c == other);
    let reversed = sketch.curves[copy_arc].reversed;
    let radius = measure_dimension(&sketch, &Kind::Radius { c: copy_circle, value: 0. }).unwrap();
    let points: Vec<_> = instance.points.iter().map(|(_, copy)| sketch.resolve_point(copy).unwrap()).collect();
    observation("copies-share-defining-points-and-arc-sense", &sketch, report.ok(), &points, points.len(), retained, reversed, radius)
}

fn release() -> String {
    let mut sketch = Sketch::new();
    let seed = sketch.add_point(at!(sketch, 4., 1.), None).unwrap();
    let seed_key = sketch.points[seed].id.clone();
    make(&mut sketch, vec![seed_key], SketchPatternKind::Circular {
        center: "origin".into(), count: 3, angle: 180., alignment: PatternAlignment::Right, reversed: false,
    });
    let left = sketch.patterns[0].instances[0].points[0].1.clone();
    let right = sketch.patterns[0].instances[1].points[0].1.clone();
    let removed = sketch.patterns[0].instances[0].constraints[0].clone();
    sketch.constraints.retain(|constraint| constraint.id != removed);
    sketch.prune_patterns();
    let released = sketch.patterns.is_empty() && sketch.constraints.is_empty();
    sketch.points[seed].pos = at!(sketch, 8., 1.);
    let report = solve(&mut sketch);
    let copies = [sketch.resolve_point(&left).unwrap(), sketch.resolve_point(&right).unwrap()];
    observation("released-copies-keep-their-geometry", &sketch, report.ok(), &copies, sketch.patterns.len(), released, false, 0.)
}

fn freeform() -> String {
    let mut sketch = Sketch::new();
    let at = [(3., 0.), (0., 4.), (-3., 0.), (2., 1.), (-1., 4.), (-2., 1.)];
    let points: Vec<_> = at.into_iter().map(|(x, y)| {
        let index = sketch.add_point(at!(sketch, x, y), None).unwrap();
        sketch.points[index].fixed = true;
        index
    }).collect();
    let [start, apex, end] = [points[0], points[1], points[2]];
    let conic = sketch.add_curve(CurveKind::Conic { a: start, b: end, apex, rho: 0.5 }, None).unwrap();
    let ellipse = sketch.add_curve(CurveKind::Ellipse { c: 0, m: start, r: 1.25 }, None).unwrap();
    let control = sketch.add_curve(CurveKind::Spline {
        pts: vec![start, apex, end], control: true, degree: 2, periodic: false, nurbs: None, handles: vec![],
    }, None).unwrap();
    let fit = sketch.add_curve(CurveKind::Spline {
        pts: vec![start, apex, end], control: false, degree: 3, periodic: false, nurbs: None, handles: points[3..].to_vec(),
    }, None).unwrap();
    let sources = [conic, ellipse, control, fit].map(|i| sketch.curves[i].id.clone()).to_vec();
    make(&mut sketch, sources, SketchPatternKind::Circular {
        center: "origin".into(), count: 2, angle: 90., alignment: PatternAlignment::Right, reversed: false,
    });
    let before = sketch.patterns[0].instances[0].curves.clone();
    if let CurveKind::Conic { rho, .. } = &mut sketch.curves[conic].kind { *rho = 0.65; }
    sketch.add_constraint(Kind::Radius { c: ellipse, value: 1.75 }, None).unwrap();
    let report = solve(&mut sketch);
    let instance = &sketch.patterns[0].instances[0];
    let copy_of = |seed: usize| {
        let (_, copy) = instance.points.iter().find(|(original, _)| *original == sketch.points[seed].id).unwrap();
        sketch.resolve_point(copy).unwrap()
    };
    let copies: Vec<_> = [start, apex, end, 0, points[3], points[4], points[5]].into_iter().map(copy_of).collect();
    let [conic_copy, ellipse_copy, control_copy, fit_copy] =
        std::array::from_fn(|i| sketch.curve_index(&instance.curves[i]).unwrap());
    let rho_ok = matches!(sketch.curves[conic_copy].kind, CurveKind::Conic { a, b, apex, rho }
        if [a, apex, b] == copies[..3] && (rho - 0.65).abs() < 1e-12);
    let CurveKind::Ellipse { c, m, r } = sketch.curves[ellipse_copy].kind else { panic!("ellipse copy") };
    let control_ok = matches!(&sketch.curves[control_copy].kind, CurveKind::Spline { pts, control: true, degree: 2, .. }
        if pts == &copies[..3]);
    let fit_ok = matches!(&sketch.curves[fit_copy].kind, CurveKind::Spline { pts, handles, control: false, .. }
        if pts == &copies[..3] && handles == &copies[4..]);
    observation("copies-follow-free-form-shape-and-defining-points", &sketch, report.ok(), &copies, copies.len(),
        instance.curves == before, rho_ok && control_ok && fit_ok && c == copies[3] && m == copies[0], r)
}

fn main() {
    println!("[{},{},{},{}]", resize(), shared_points(), release(), freeform());
}
