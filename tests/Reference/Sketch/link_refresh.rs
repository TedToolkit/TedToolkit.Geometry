use solidcraft_sketch::{
    Analysis, ConstraintKind as Kind, LinkGeom, LinkKind, LinkSource, Sketch, TwoCircles, flips_from_stored,
    measure_dimension, side_flips_from_stored, solve, solve_after_edit, solve_after_link_move,
};

macro_rules! at {
    ($sketch:expr, $x:expr, $y:expr) => {{
        let mut point = $sketch.point(0).unwrap();
        (point.x, point.y) = ($x, $y);
        point
    }};
}

fn source(name: &str) -> LinkSource {
    LinkSource::SketchCurve { sketch: 1, curve: name.into() }
}

fn add(sketch: &mut Sketch, kind: Kind) {
    sketch.add_constraint(kind, None).unwrap();
}

fn refresh(name: &str, stored: &Sketch, sketch: &mut Sketch, points: &[usize], circles: &[usize]) -> String {
    let before = sketch.positions_in(stored);
    let old = stored.driving_values();
    let mut report = solve_after_edit(sketch, &old, before.as_deref());
    let needs_walk = !report.keeps_orientation() || !flips_from_stored(sketch, stored).is_empty();
    let mut walked = false;
    if needs_walk {
        if let Some(result) = solve_after_link_move(sketch, stored, &old, Analysis::Full) {
            report = result;
            walked = true;
        }
    }
    let kept = report.keeps_orientation() && side_flips_from_stored(sketch, stored).is_empty();
    let positions: Vec<_> = points.iter().map(|&id| {
        let point = sketch.point(id).unwrap();
        format!("[{},{}]", point.x, point.y)
    }).collect();
    let radii: Vec<_> = circles.iter().map(|&c| measure_dimension(sketch, &Kind::Radius { c, value: 0. }).unwrap().to_string()).collect();
    format!(r#"{{"name":"{name}","kept":{kept},"walked":{walked},"points":[{}],"radii":[{}]}}"#, positions.join(","), radii.join(","))
}

fn line_offset() -> String {
    let mut stored = Sketch::new();
    let rail = |sk: &Sketch, y| [LinkGeom::Line(at!(sk, 0., y), at!(sk, 80., y))];
    let link = stored.add_link(LinkKind::Project, source("rail"), &rail(&stored, 50.)).unwrap();
    let l = stored.link_curves(&link)[0];
    let p = stored.add_point(at!(stored, 40., 45.), None).unwrap();
    add(&mut stored, Kind::DistanceX { p: 0, q: p, value: 40. });
    add(&mut stored, Kind::PointLineDistance { p, l, value: 5. });
    assert!(solve(&mut stored).ok());
    let mut sketch = stored.clone();
    assert!(!sketch.update_link(&link, &rail(&stored, 20.)).unwrap());
    let mut points = sketch.link_points(&link);
    points.push(p);
    refresh("point-stays-on-its-side-of-a-moving-line", &stored, &mut sketch, &points, &[])
}

fn axis_side() -> String {
    let mut stored = Sketch::new();
    let linked = [LinkGeom::Point(at!(stored, 80., 50.))];
    let source = LinkSource::SketchPoint { sketch: 1, point: "pin".into() };
    let link = stored.add_link(LinkKind::Project, source, &linked).unwrap();
    let q = stored.link_points(&link)[0];
    let p = stored.add_point(at!(stored, 40., 45.), None).unwrap();
    add(&mut stored, Kind::DistanceX { p: 0, q: p, value: 40. });
    add(&mut stored, Kind::DistanceY { p: q, q: p, value: 5. });
    assert!(solve(&mut stored).ok());
    let mut sketch = stored.clone();
    assert!(!sketch.update_link(&link, &[LinkGeom::Point(at!(stored, 80., 20.))]).unwrap());
    refresh("axis-distance-follows-a-moving-link", &stored, &mut sketch, &[q, p], &[])
}

fn corner() -> String {
    let mut stored = Sketch::new();
    let rail = |sk: &Sketch, y| [LinkGeom::Line(at!(sk, 0., y), at!(sk, 80., y))];
    let link = stored.add_link(LinkKind::Project, source("rail"), &rail(&stored, 50.)).unwrap();
    let ends = stored.link_points(&link);
    let p = stored.add_point(at!(stored, 40., 20.), None).unwrap();
    for &end in &ends {
        add(&mut stored, Kind::Distance { p: end, q: p, value: 50. });
    }
    assert!(solve(&mut stored).ok());
    let mut sketch = stored.clone();
    assert!(!sketch.update_link(&link, &rail(&stored, -200.)).unwrap());
    refresh("corner-follows-two-moving-anchors", &stored, &mut sketch, &[ends[0], ends[1], p], &[])
}

fn tangent_circle() -> String {
    let mut stored = Sketch::new();
    let circle = |sk: &Sketch, y| [LinkGeom::Circle(at!(sk, 0., y), 3.)];
    let link = stored.add_link(LinkKind::Project, source("circle"), &circle(&stored, 0.)).unwrap();
    let c = stored.link_curves(&link)[0];
    let center = stored.link_points(&link)[0];
    let l = stored.add_line(at!(stored, -20., 3.), at!(stored, 20., 3.), None, None, None).unwrap();
    let (a, b) = stored.curves[l].kind.ends().unwrap();
    add(&mut stored, Kind::Horizontal { l });
    add(&mut stored, Kind::Tangent { a: l, b: c });
    add(&mut stored, Kind::DistanceX { p: a, q: center, value: 20. });
    add(&mut stored, Kind::Length { l, value: 40. });
    assert!(solve(&mut stored).ok());
    let mut sketch = stored.clone();
    assert!(!sketch.update_link(&link, &circle(&stored, 2000.)).unwrap());
    refresh("line-keeps-its-tangent-side-of-a-distant-circle", &stored, &mut sketch, &[center, a, b], &[c])
}

fn nested_radius() -> String {
    let mut stored = Sketch::new();
    let circle = |sk: &Sketch, radius| [LinkGeom::Circle(at!(sk, 0., 0.), radius)];
    let link = stored.add_link(LinkKind::Project, source("rim"), &circle(&stored, 25.)).unwrap();
    let fixed = stored.link_curves(&link)[0];
    let center = stored.link_points(&link)[0];
    let moving = stored.add_circle(at!(stored, 0., 0.), 30., None, None).unwrap();
    let solidcraft_sketch::CurveKind::Circle { c: ring, .. } = stored.curves[moving].kind else { panic!("arc kind"); };
    add(&mut stored, Kind::Coincident { p: center, q: ring });
    add(&mut stored, Kind::CircleCircleDistance { a: moving, b: fixed, value: 5., circles: TwoCircles::Nested });
    assert!(solve(&mut stored).ok());
    let mut sketch = stored.clone();
    assert!(!sketch.update_link(&link, &circle(&stored, 50.)).unwrap());
    refresh("nested-circle-keeps-radius-order-after-source-growth", &stored, &mut sketch, &[center, ring], &[fixed, moving])
}

fn rotated_axes() -> String {
    let mut stored = Sketch::new();
    let link = stored.add_link(LinkKind::Project, source("axis"),
        &[LinkGeom::Line(at!(stored, 2., 2.), at!(stored, 12., 2.))]).unwrap();
    let axis = stored.link_curves(&link)[0];
    let ab = stored.add_line(at!(stored, 0., 0.), at!(stored, 5., 0.), Some(0), None, None).unwrap();
    let ac = stored.add_line(at!(stored, 0., 0.), at!(stored, 0., 5.), Some(0), None, None).unwrap();
    let b = stored.curves[ab].kind.ends().unwrap().1;
    let c = stored.curves[ac].kind.ends().unwrap().1;
    add(&mut stored, Kind::Length { l: ab, value: 5. });
    add(&mut stored, Kind::Length { l: ac, value: 5. });
    add(&mut stored, Kind::Parallel { a: axis, b: ab });
    add(&mut stored, Kind::Perpendicular { a: axis, b: ac });
    assert!(solve(&mut stored).ok());
    let mut sketch = stored.clone();
    assert!(!sketch.update_link(&link, &[LinkGeom::Line(at!(stored, 2., 2.), at!(stored, 2., 12.))]).unwrap());
    refresh("linked-axis-turns-parallel-and-square-lines", &stored, &mut sketch, &[b, c], &[])
}

fn moved_arc() -> String {
    let mut stored = Sketch::new();
    let link = stored.add_link(LinkKind::Project, source("arc"), &[LinkGeom::Arc {
        c: at!(stored, 0., 0.), a: at!(stored, 4., 0.), b: at!(stored, 0., 4.),
    }]).unwrap();
    let curve = stored.link_curves(&link)[0];
    let point = stored.add_point(at!(stored, 4. / 2.0_f64.sqrt(), 4. / 2.0_f64.sqrt()), None).unwrap();
    add(&mut stored, Kind::PointAlong { p: point, c: curve, at: 0.5 });
    assert!(solve(&mut stored).ok());
    let mut sketch = stored.clone();
    assert!(!sketch.update_link(&link, &[LinkGeom::Arc {
        c: at!(stored, 10., 20.), a: at!(stored, 10., 27.), b: at!(stored, 3., 20.),
    }]).unwrap());
    refresh("point-along-a-refreshed-arc", &stored, &mut sketch, &[point], &[])
}

fn tangent_to_reshaped_arc() -> String {
    let mut stored = Sketch::new();
    let link = stored.add_link(LinkKind::Project, source("arc"), &[LinkGeom::Arc {
        c: at!(stored, 0., 0.), a: at!(stored, 3., 0.), b: at!(stored, -3., 0.),
    }]).unwrap();
    let arc = stored.link_curves(&link)[0];
    let solidcraft_sketch::CurveKind::Arc { c: center, .. } = stored.curves[arc].kind else { panic!("arc kind"); };
    let line = stored.add_line(at!(stored, -20., 3.), at!(stored, 20., 3.), None, None, None).unwrap();
    let (a, b) = stored.curves[line].kind.ends().unwrap();
    add(&mut stored, Kind::Horizontal { l: line });
    add(&mut stored, Kind::Tangent { a: line, b: arc });
    add(&mut stored, Kind::DistanceX { p: a, q: center, value: 20. });
    add(&mut stored, Kind::Length { l: line, value: 40. });
    assert!(solve(&mut stored).ok());
    let mut sketch = stored.clone();
    assert!(!sketch.update_link(&link, &[LinkGeom::Arc {
        c: at!(stored, 0., 100.), a: at!(stored, 5., 100.), b: at!(stored, -3., 104.),
    }]).unwrap());
    refresh("tangent-to-a-reshaped-distant-arc", &stored, &mut sketch, &[center, a, b], &[])
}

fn unavailable_link() -> String {
    let mut stored = Sketch::new();
    let first = stored.add_link(LinkKind::Project, source("lost"), &[LinkGeom::Point(at!(stored, 2., 3.))]).unwrap();
    let second = stored.add_link(LinkKind::Project, source("frozen"), &[LinkGeom::Circle(at!(stored, 20., 30.), 5.)]).unwrap();
    let p = stored.link_points(&first)[0];
    let circle = stored.link_curves(&second)[0];
    let q = stored.link_points(&second)[0];
    assert!(solve(&mut stored).ok());
    let mut sketch = stored.clone();
    sketch.set_link_lost(&first, true);
    sketch.set_link_frozen(&second, true).unwrap();
    refresh("lost-and-frozen-links-use-stored-geometry", &stored, &mut sketch, &[p, q], &[circle])
}

fn impossible_refresh() -> String {
    let mut stored = Sketch::new();
    let link = stored.add_link(LinkKind::Project, source("rail"),
        &[LinkGeom::Line(at!(stored, 0., 0.), at!(stored, 6., 0.))]).unwrap();
    let ends = stored.link_points(&link);
    let p = stored.add_point(at!(stored, 3., 4.), None).unwrap();
    for &end in &ends {
        add(&mut stored, Kind::Distance { p: end, q: p, value: 5. });
    }
    assert!(solve(&mut stored).ok());
    let mut sketch = stored.clone();
    assert!(!sketch.update_link(&link, &[LinkGeom::Line(at!(stored, 0., 0.), at!(stored, 30., 0.))]).unwrap());
    refresh("unreachable-corner-after-source-refresh", &stored, &mut sketch, &[ends[0], ends[1], p], &[])
}

fn main() {
    let scenarios = [line_offset(), axis_side(), corner(), tangent_circle(), nested_radius(), rotated_axes(),
        moved_arc(), tangent_to_reshaped_arc(), unavailable_link(), impossible_refresh()];
    println!("[{}]", scenarios.join(","));
}
