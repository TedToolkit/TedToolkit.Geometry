use solidcraft_sketch::{Analysis, ConstraintKind as Kind, OffsetChain, Sketch, measure_dimension, solve};

macro_rules! at {
    ($sketch:expr, $x:expr, $y:expr) => {{
        let mut point = $sketch.point(0).unwrap();
        (point.x, point.y) = ($x, $y);
        point
    }};
}

fn add(sketch: &mut Sketch, kind: Kind) -> String {
    sketch.add_constraint(kind, None).unwrap()
}

fn bind(sketch: &mut Sketch, source: usize, output: usize, distance: f64, forward: bool) -> String {
    let source = sketch.curves[source].id.clone();
    let output = sketch.curves[output].id.clone();
    sketch.offsets.push(OffsetChain {
        sources: vec![(source, forward)], outputs: vec![output.clone()], distance, closed: false, topology: None,
    });
    output
}

fn observe(name: &str, sketch: &Sketch, success: bool, degrees: usize, points: &[usize], radii: &[f64]) -> String {
    let points: Vec<_> = points.iter().map(|&index| {
        let point = sketch.point(index).unwrap();
        format!("[{},{}]", point.x, point.y)
    }).collect();
    let radii: Vec<_> = radii.iter().map(|radius| radius.to_string()).collect();
    format!(r#"{{"name":"{name}","succeeded":{success},"degrees":{degrees},"points":[{}],"radii":[{}]}}"#, points.join(","), radii.join(","))
}

fn rotate_line() -> String {
    let mut sketch = Sketch::new();
    let source = sketch.add_line(at!(sketch, 0., 0.), at!(sketch, 8., 0.), Some(0), None, None).unwrap();
    let output = sketch.add_line(at!(sketch, 0., 2.), at!(sketch, 8., 2.), None, None, None).unwrap();
    let (a, b) = sketch.curves[output].kind.ends().unwrap();
    let witness = sketch.add_point(at!(sketch, 0., 2.), None).unwrap();
    bind(&mut sketch, source, output, 2., true);
    add(&mut sketch, Kind::Length { l: source, value: 8. });
    let angle = add(&mut sketch, Kind::LineAngle { l: source, value: 0. });
    add(&mut sketch, Kind::Parallel { a: source, b: output });
    add(&mut sketch, Kind::Coincident { p: a, q: witness });
    sketch.refresh_offsets().unwrap();
    assert!(solve(&mut sketch).ok());
    sketch.constraints.iter_mut().find(|constraint| constraint.id == angle).unwrap().kind.set_value(std::f64::consts::FRAC_PI_2);
    assert!(solve(&mut sketch).ok());
    sketch.refresh_offsets().unwrap();
    let report = solve(&mut sketch);
    observe("line-rotates-with-an-attached-point", &sketch, report.ok(), report.dof, &[a, b, witness], &[])
}

fn resize_circle() -> String {
    let mut sketch = Sketch::new();
    let c = sketch.add_point(at!(sketch, 4., 3.), None).unwrap();
    let source = sketch.add_circle(at!(sketch, 4., 3.), 5., Some(c), None).unwrap();
    let output = sketch.add_circle(at!(sketch, 4., 3.), 3., Some(c), None).unwrap();
    let offset = bind(&mut sketch, source, output, 2., true);
    add(&mut sketch, Kind::Radius { c: source, value: 6. });
    add(&mut sketch, Kind::DistanceX { p: 0, q: c, value: 7. });
    add(&mut sketch, Kind::OffsetDistance { output: offset, value: 3., reverse: true });
    assert!(solve(&mut sketch).ok());
    sketch.refresh_offsets().unwrap();
    let report = solve(&mut sketch);
    let radii: Vec<_> = [source, output].into_iter().map(|c| measure_dimension(&sketch, &Kind::Radius { c, value: 0. }).unwrap()).collect();
    observe("circle-shares-its-movable-center-and-driven-radius", &sketch, report.ok(), report.dof, &[c], &radii)
}

fn reversed_arc() -> String {
    let mut sketch = Sketch::new();
    let c = sketch.add_point(at!(sketch, 1., 2.), None).unwrap();
    let source = sketch.add_arc(at!(sketch, 1., 2.), at!(sketch, 6., 2.), at!(sketch, 1., 7.), [Some(c), None, None], None).unwrap();
    let output = sketch.add_arc(at!(sketch, 1., 2.), at!(sketch, 8., 2.), at!(sketch, 1., 9.), [Some(c), None, None], None).unwrap();
    sketch.curves[output].reversed = true;
    bind(&mut sketch, source, output, 2., false);
    let (a, b) = sketch.curves[source].kind.ends().unwrap();
    let (oa, ob) = sketch.curves[output].kind.ends().unwrap();
    for (point, dx, dy) in [(c, 3., -1.), (a, 3., -1.), (b, 3., -1.)] {
        sketch.points[point].pos.x += dx;
        sketch.points[point].pos.y += dy;
        sketch.points[point].fixed = true;
    }
    sketch.refresh_offsets().unwrap();
    let report = solve(&mut sketch);
    let radius = measure_dimension(&sketch, &Kind::Radius { c: output, value: 0. }).unwrap();
    observe("reversed-arc-follows-its-translated-source", &sketch, report.ok(), report.dof, &[c, oa, ob], &[radius])
}

fn collapse() -> String {
    let mut sketch = Sketch::new();
    let source = sketch.add_circle(at!(sketch, 0., 0.), 5., Some(0), None).unwrap();
    let output = sketch.add_circle(at!(sketch, 0., 0.), 3., Some(0), None).unwrap();
    bind(&mut sketch, source, output, 2., true);
    sketch.refresh_offsets().unwrap();
    let before = sketch.clone();
    sketch.offsets[0].distance = 5.;
    let retained = sketch.clone();
    let success = sketch.refresh_offsets().is_ok();
    assert!(sketch == retained);
    let radius = measure_dimension(&before, &Kind::Radius { c: output, value: 0. }).unwrap();
    observe("collapsed-circle-refuses-the-update", &before, success, 0, &[], &[radius])
}

fn dependent_lines() -> String {
    let mut sketch = Sketch::new();
    let source = sketch.add_line(at!(sketch, 0., 0.), at!(sketch, 5., 0.), Some(0), None, None).unwrap();
    let middle = sketch.add_line(at!(sketch, 0., 2.), at!(sketch, 5., 2.), None, None, None).unwrap();
    let output = sketch.add_line(at!(sketch, 5., -1.), at!(sketch, 0., -1.), None, None, None).unwrap();
    let end = sketch.curves[source].kind.ends().unwrap().1;
    sketch.points[end].fixed = true;
    let (a, b) = sketch.curves[output].kind.ends().unwrap();
    bind(&mut sketch, source, middle, 2., true);
    bind(&mut sketch, middle, output, 3., false);
    sketch.refresh_offsets().unwrap();
    let report = solve(&mut sketch);
    observe("dependent-lines-follow-source-order", &sketch, report.ok(), report.dof, &[a, b], &[])
}

fn old_output_blocks_source() -> String {
    let mut sketch = Sketch::new();
    let source = sketch.add_line(at!(sketch, 0., 0.), at!(sketch, 8., 0.), Some(0), None, None).unwrap();
    let output = sketch.add_line(at!(sketch, 0., 2.), at!(sketch, 8., 2.), None, None, None).unwrap();
    bind(&mut sketch, source, output, 2., true);
    add(&mut sketch, Kind::Horizontal { l: source });
    let length = add(&mut sketch, Kind::Length { l: source, value: 8. });
    add(&mut sketch, Kind::Equal { a: source, b: output });
    sketch.refresh_offsets().unwrap();
    assert!(solve(&mut sketch).ok());
    let stored = sketch.driving_values();
    let positions: Vec<_> = sketch.points.iter().map(|point| point.pos).collect();
    sketch.constraints.iter_mut().find(|constraint| constraint.id == length).unwrap().kind.set_value(12.);
    assert!(!solve(&mut sketch).ok());
    let report = sketch.solve_after_offset_edit(&stored, Some(&positions), Analysis::Full).expect("source-only retry");
    let end = sketch.curves[source].kind.ends().unwrap().1;
    let (a, b) = sketch.curves[output].kind.ends().unwrap();
    observe("stale-offset-attachment-blocks-source-edit", &sketch, report.ok(), report.dof, &[end, a, b], &[])
}

fn tangent_follows_offset(move_distance: bool) -> String {
    let mut sketch = Sketch::new();
    let source = sketch.add_line(at!(sketch, 0., 0.), at!(sketch, 8., 0.), Some(0), None, None).unwrap();
    let output = sketch.add_line(at!(sketch, 0., 2.), at!(sketch, 8., 2.), None, None, None).unwrap();
    let (start, end) = sketch.curves[output].kind.ends().unwrap();
    let center = sketch.add_point(at!(sketch, 0., 3.), None).unwrap();
    let caps = sketch.add_circle(at!(sketch, 0., 3.), 1., Some(center), None).unwrap();
    let leg = sketch.add_line_pts(start, center, None).unwrap();
    let output_id = bind(&mut sketch, source, output, 2., true);
    let distance = add(&mut sketch, Kind::OffsetDistance { output: output_id, value: 2., reverse: false });
    add(&mut sketch, Kind::Length { l: source, value: 8. });
    let angle = add(&mut sketch, Kind::LineAngle { l: source, value: 0. });
    add(&mut sketch, Kind::Radius { c: caps, value: 1. });
    add(&mut sketch, Kind::Perpendicular { a: output, b: leg });
    add(&mut sketch, Kind::Tangent { a: output, b: caps });
    sketch.refresh_offsets().unwrap();
    assert!(solve(&mut sketch).ok());
    let stored = sketch.driving_values();
    let positions: Vec<_> = sketch.points.iter().map(|p| p.pos).collect();
    let (name, edited, value) = if move_distance {
        ("tangent-keeps-its-side-as-the-offset-distance-changes", distance, 6.)
    } else {
        ("tangent-keeps-its-side-on-a-turning-offset", angle, 150_f64.to_radians())
    };
    sketch.constraints.iter_mut().find(|constraint| constraint.id == edited).unwrap().kind.set_value(value);
    let report = sketch.solve_after_offset_edit(&stored, Some(&positions), Analysis::Full).expect("moving tangent attachment");
    assert!(report.keeps_orientation());
    observe(name, &sketch, report.ok(), report.dof,
        &[sketch.curves[source].kind.ends().unwrap().1, start, end, center], &[])
}

fn tangent_follows_turning_arc() -> String {
    let mut sketch = Sketch::new();
    let source = sketch.add_arc(at!(sketch, 0., 0.), at!(sketch, 5., 0.), at!(sketch, 0., 5.), [Some(0), None, None], None).unwrap();
    let output = sketch.add_arc(at!(sketch, 0., 0.), at!(sketch, 4., 0.), at!(sketch, 0., 4.), [Some(0), None, None], None).unwrap();
    let (a, b) = sketch.curves[source].kind.ends().unwrap();
    let (start, end) = sketch.curves[output].kind.ends().unwrap();
    let tip = sketch.add_point(at!(sketch, 4., 3.), None).unwrap();
    let leg = sketch.add_line_pts(start, tip, None).unwrap();
    sketch.points[a].fixed = true;
    sketch.points[b].fixed = true;
    bind(&mut sketch, source, output, 1., true);
    add(&mut sketch, Kind::Length { l: leg, value: 3. });
    add(&mut sketch, Kind::Tangent { a: output, b: leg });
    sketch.refresh_offsets().unwrap();
    assert!(solve(&mut sketch).ok());
    let stored = sketch.driving_values();
    let positions: Vec<_> = sketch.points.iter().map(|p| p.pos).collect();
    let (sin, cos) = 150_f64.to_radians().sin_cos();
    sketch.points[a].pos = at!(sketch, 5. * cos, 5. * sin);
    sketch.points[b].pos = at!(sketch, -5. * sin, 5. * cos);
    let report = sketch.solve_after_offset_edit(&stored, Some(&positions), Analysis::Full).expect("turning arc attachment");
    assert!(report.keeps_orientation());
    observe("tangent-line-follows-a-turning-offset-arc", &sketch, report.ok(), report.dof, &[start, end, tip], &[])
}

fn main() {
    println!("[{},{},{},{},{},{},{},{},{}]", rotate_line(), resize_circle(), reversed_arc(), collapse(), dependent_lines(),
        old_output_blocks_source(), tangent_follows_offset(false), tangent_follows_offset(true), tangent_follows_turning_arc());
}
