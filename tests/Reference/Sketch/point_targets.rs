use solidcraft_sketch::{Analysis, ConstraintKind, Hold, Sketch, move_point_towards, side_flips_from_stored, solve, solve_with};

fn point(sketch: &mut Sketch, x: f64, y: f64) -> usize {
    let mut at = sketch.point(0).expect("native origin");
    at.x = x;
    at.y = y;
    sketch.add_point(at, None).expect("fixture point")
}

fn observe(sketch: &Sketch, name: &str, succeeded: bool, points: &[usize], folded: bool) -> String {
    let positions: Vec<_> = points.iter().map(|&id| {
        let at = sketch.point(id).expect("fixture point");
        format!("[{},{}]", at.x, at.y)
    }).collect();
    format!(r#"{{"name":"{name}","succeeded":{succeeded},"folded":{folded},"points":[{}]}}"#, positions.join(","))
}

fn held_case(name: &str, sketch: &mut Sketch, targets: &[(usize, f64, f64)], points: &[usize]) -> String {
    assert!(solve(sketch).ok());
    let before: Vec<_> = sketch.points.iter().map(|point| point.pos).collect();
    let hold = Hold { points: targets.iter().map(|&(id, _, _)| id).collect(), radii: vec![] };
    for &(id, x, y) in targets {
        sketch.points[id].pos.x = x;
        sketch.points[id].pos.y = y;
    }
    let report = solve_with(sketch, &hold, Some(&before), Analysis::StatusOnly, None);
    observe(sketch, name, report.ok() && report.folded.is_empty(), points, !report.folded.is_empty())
}

fn held_coincident_points() -> String {
    let mut sketch = Sketch::new();
    let a = point(&mut sketch, 2.0, 3.0);
    let follower = point(&mut sketch, 2.0, 3.0);
    let other = point(&mut sketch, 8.0, 1.0);
    sketch.add_constraint(ConstraintKind::Coincident { p: a, q: follower }, None).unwrap();
    held_case("held-coincident-points", &mut sketch, &[(a, 3.0, 7.0), (other, 9.0, 2.0)], &[a, follower, other])
}

fn held_line_endpoint() -> String {
    let mut sketch = Sketch::new();
    let a = point(&mut sketch, 40.0, 30.0);
    let b = point(&mut sketch, 0.0, 30.0);
    let on_line = point(&mut sketch, 20.0, 30.0);
    let other = point(&mut sketch, 20.0, 0.0);
    let line = sketch.add_line_pts(a, b, None).unwrap();
    sketch.add_line_pts(on_line, other, None).unwrap();
    sketch.add_constraint(ConstraintKind::PointOnCurve { p: on_line, c: line }, None).unwrap();
    held_case("held-endpoint-and-sliding-point", &mut sketch, &[(b, 1.0, 31.0)], &[a, b, on_line, other])
}

fn impossible_hold() -> String {
    let mut sketch = Sketch::new();
    let a = point(&mut sketch, 5.0, 0.0);
    let other = point(&mut sketch, 8.0, 1.0);
    sketch.add_constraint(ConstraintKind::Distance { p: 0, q: a, value: 5.0 }, None).unwrap();
    held_case("impossible-held-distance", &mut sketch, &[(a, 8.0, 0.0), (other, 9.0, 2.0)], &[a, other])
}

fn feasible_case(name: &str, sketch: &mut Sketch, p: usize, x: f64, y: f64, points: &[usize]) -> String {
    assert!(solve(sketch).ok());
    let mut target = sketch.point(0).unwrap();
    target.x = x;
    target.y = y;
    let succeeded = move_point_towards(sketch, p, target, 2.0, None, |_, _| true);
    observe(sketch, name, succeeded, points, false)
}

fn feasible_axis() -> String {
    let mut sketch = Sketch::new();
    let a = point(&mut sketch, 3.0, 0.0);
    let other = point(&mut sketch, 8.0, 1.0);
    sketch.add_constraint(ConstraintKind::HorizontalPoints { p: 0, q: a }, None).unwrap();
    feasible_case("axis-target-retains-locked-coordinate", &mut sketch, a, 7.0, 2.0, &[a, other])
}

fn feasible_circle(antipode: bool) -> String {
    let mut sketch = Sketch::new();
    let a = point(&mut sketch, if antipode { -5.0 } else { 5.0 }, 0.0);
    let other = point(&mut sketch, 8.0, 1.0);
    sketch.add_constraint(ConstraintKind::Distance { p: 0, q: a, value: 5.0 }, None).unwrap();
    let (name, x, y) = if antipode { ("circle-target-opposite-the-start", 8.0, 0.0) }
        else { ("circle-target-outside-the-locus", 3.0, 9.0) };
    feasible_case(name, &mut sketch, a, x, y, &[a, other])
}

fn determined_point() -> String {
    let mut sketch = Sketch::new();
    let a = point(&mut sketch, 3.0, 0.0);
    sketch.add_constraint(ConstraintKind::HorizontalPoints { p: 0, q: a }, None).unwrap();
    sketch.add_constraint(ConstraintKind::DistanceX { p: 0, q: a, value: 3.0 }, None).unwrap();
    feasible_case("no-freedom-for-point-target", &mut sketch, a, 7.0, 2.0, &[a])
}

fn non_flipping_motion(tangent: bool) -> String {
    let mut sketch = Sketch::new();
    let end = point(&mut sketch, 5.0, 0.0);
    let side = point(&mut sketch, 0.0, 5.0);
    sketch.points[side].fixed = true;
    let line = sketch.add_line_pts(0, end, None).unwrap();
    sketch.add_constraint(ConstraintKind::Horizontal { l: line }, None).unwrap();
    let name = if tangent {
        let circle = sketch.add_circle(sketch.point(side).unwrap(), 5.0, Some(side), None).unwrap();
        sketch.add_constraint(ConstraintKind::Radius { c: circle, value: 5.0 }, None).unwrap();
        sketch.add_constraint(ConstraintKind::Tangent { a: line, b: circle }, None).unwrap();
        "keep-progress-before-a-reversed-tangent"
    } else {
        sketch.add_constraint(ConstraintKind::PointLineDistance { p: side, l: line, value: 5.0 }, None).unwrap();
        "keep-progress-before-a-reversed-line"
    };
    assert!(solve(&mut sketch).ok());
    let mut target = sketch.point(end).unwrap();
    target.x = -5.0;

    let succeeded = move_point_towards(&mut sketch, end, target, 2.0, None, |before, trial| {
        let directed_side = trial.point(end).unwrap().x;
        directed_side > 1e-12 && side_flips_from_stored(trial, before).is_empty()
    });
    observe(&sketch, name, succeeded, &[end, side], false)
}

fn indirect_distance_order() -> String {
    let mut sketch = Sketch::new();
    let end = point(&mut sketch, 8.0, 6.0);
    let mirror_start = point(&mut sketch, 2.4, 1.8);
    let mirror_end = point(&mut sketch, 1.8, 2.6);
    for fixed in [end, mirror_start, mirror_end] {
        sketch.points[fixed].fixed = true;
    }
    let image = point(&mut sketch, 4.8, 3.6);
    let on_line = point(&mut sketch, 6.4, 4.8);
    let rail = sketch.add_line_pts(0, end, None).unwrap();
    let mirror = sketch.add_line_pts(mirror_start, mirror_end, None).unwrap();
    sketch.add_constraint(ConstraintKind::Symmetric { p: 0, q: image, l: mirror }, None).unwrap();
    sketch.add_constraint(ConstraintKind::PointOnCurve { p: on_line, c: rail }, None).unwrap();
    let distance = sketch.add_constraint(ConstraintKind::Distance { p: image, q: on_line, value: 2.0 }, None).unwrap();
    assert!(solve(&mut sketch).ok());
    let stored = sketch.clone();
    // The reversed placement still solves every equation. The native side check
    // finds its order from the rail membership of only one of the two points.
    sketch.points[on_line].pos.x = 3.2;
    sketch.points[on_line].pos.y = 2.4;
    let succeeded = solve(&mut sketch).ok();
    let folded = side_flips_from_stored(&sketch, &stored).contains(&distance);
    observe(&sketch, "reverse-a-distance-from-an-indirectly-collinear-point", succeeded, &[image, on_line], folded)
}

fn reversed_base(as_segments: bool) -> String {
    let mut sketch = Sketch::new();
    let end = point(&mut sketch, 40.0, 0.0);
    let apex = point(&mut sketch, 20.0, 15.0);
    for anchor in [0, end] {
        let relation = if as_segments {
            let l = sketch.add_line_pts(anchor, apex, None).unwrap();
            ConstraintKind::Length { l, value: 25.0 }
        } else {
            ConstraintKind::Distance { p: anchor, q: apex, value: 25.0 }
        };
        sketch.add_constraint(relation, None).unwrap();
    }
    let name = if as_segments { "retain-the-joint-side-of-reversed-length-anchors" }
        else { "retain-the-apex-side-of-a-reversed-base" };
    held_case(name, &mut sketch, &[(end, -40.0, 0.0)], &[0, end, apex])
}

fn reversed_indirect_anchor() -> String {
    let mut sketch = Sketch::new();
    let end = point(&mut sketch, 40.0, 0.0);
    let first = point(&mut sketch, 20.0, 15.0);
    let second = point(&mut sketch, 8.0, 14.0);
    for (p, q, value) in [(0, first, 25.0), (end, first, 25.0),
                            (0, second, 260.0_f64.sqrt()), (first, second, 145.0_f64.sqrt())] {
        sketch.add_constraint(ConstraintKind::Distance { p, q, value }, None).unwrap();
    }
    held_case("retain-a-branch-through-an-indirect-anchor", &mut sketch, &[(end, -40.0, 0.0)],
              &[0, end, first, second])
}

fn reversed_mixed_loci(use_circle: bool) -> String {
    let mut sketch = Sketch::new();
    let end = point(&mut sketch, 12.0, 0.0);
    let alias = point(&mut sketch, 12.0, 0.0);
    let contact = point(&mut sketch, 5.0, 0.0);
    let line = sketch.add_line_pts(0, alias, None).unwrap();
    sketch.add_constraint(ConstraintKind::Coincident { p: end, q: alias }, None).unwrap();
    sketch.add_constraint(ConstraintKind::PointOnCurve { p: contact, c: line }, None).unwrap();
    if use_circle {
        let circle = sketch.add_circle(sketch.point(0).unwrap(), 5.0, Some(0), None).unwrap();
        sketch.curves[circle].fixed = true;
        sketch.add_constraint(ConstraintKind::PointOnCurve { p: contact, c: circle }, None).unwrap();
    } else {
        sketch.add_constraint(ConstraintKind::Distance { p: 0, q: contact, value: 5.0 }, None).unwrap();
    }
    let name = if use_circle { "retain-the-branch-of-a-line-and-circle" }
        else { "retain-the-branch-of-a-line-and-distance" };
    held_case(name, &mut sketch, &[(end, -12.0, 0.0)], &[0, end, alias, contact])
}

fn main() {
    let cases = [held_coincident_points(), held_line_endpoint(), impossible_hold(), feasible_axis(),
        feasible_circle(false), feasible_circle(true), determined_point(), non_flipping_motion(false), non_flipping_motion(true),
        indirect_distance_order(), reversed_base(false), reversed_base(true), reversed_indirect_anchor(),
        reversed_mixed_loci(false), reversed_mixed_loci(true)];
    println!("[{}]", cases.join(","));
}
