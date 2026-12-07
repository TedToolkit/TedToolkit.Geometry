use solidcraft_kernel::api::record::{Plane, Vec2, Vec3, brep::{Curve, Frame}};
use solidcraft_sketch::{
    Axis, LinkKind, LinkSource, ModelPlane, OriginPlane, PlaneOf, Sketch, SketchFrame,
    WireConstraint, WireConstraintKind as Kind, WireCurve, WirePoint, WireSpace, arc_sweep,
};
use std::f64::consts::{FRAC_PI_2, FRAC_1_SQRT_2, PI, TAU};

macro_rules! position {
    ($coordinates:expr) => {{
        let [x, y, z] = $coordinates;
        let mut at = PlaneOf::from(OriginPlane::Xy).frame().unwrap().0;
        (at.x, at.y, at.z) = (x, y, z);
        at
    }};
}

fn wire(sketch: &mut Sketch, points: &[[f64; 3]]) -> Vec<WirePoint> {
    let fit: Vec<_> = points.iter().map(|&point| position!(point)).collect();
    let id = sketch.add_drawn_wire_in(&fit, WireSpace::Component).unwrap();
    (0..fit.len()).map(|index| WirePoint { wire: id.clone(), index }).collect()
}

fn arc(sketch: &mut Sketch, points: [[f64; 3]; 3]) -> Vec<WirePoint> {
    let fit = points.map(|point| position!(point));
    let id = sketch.add_drawn_arc_in(&fit, WireSpace::Component).unwrap();
    (0..3).map(|index| WirePoint { wire: id.clone(), index }).collect()
}

fn add(sketch: &mut Sketch, constraint: Kind) {
    sketch.add_wire_constraint(constraint).unwrap();
}

fn fix(sketch: &mut Sketch, point: &WirePoint, target: [f64; 3]) {
    add(sketch, Kind::Fix { p: point.clone(), at: position!(target), exprs: None });
}

fn observe(name: &str, sketch: &mut Sketch, points: &[WirePoint]) -> String {
    observe_with_hold(name, sketch, points, None)
}

fn observe_with_hold(name: &str, sketch: &mut Sketch, points: &[WirePoint], hold: Option<&WirePoint>) -> String {
    let report = sketch.solve_wires(hold);
    let positions: Vec<_> = points.iter().map(|p| {
        let at = sketch.wire_point_at(p).unwrap();
        format!("[{},{},{}]", at.x, at.y, at.z)
    }).collect();
    let measurements: Vec<_> = sketch.wire_constraints.iter().map(|c|
        sketch.measure_wire_dimension(&c.kind).map_or("null".to_owned(), |value| value.to_string())).collect();
    let mut failing: Vec<_> = report.failing.iter().map(|id|
        sketch.wire_constraints.iter().position(|c| c.id == *id).unwrap()).collect();
    failing.sort_unstable();
    let oversized = report.oversized.map_or("null".to_owned(), |value| value.to_string());
    let oversized_rows = report.oversized_rows.map_or("null".to_owned(), |value| value.to_string());
    let arcs: Vec<_> = sketch.wires.iter().filter_map(|wire| wire.arc.as_ref()).map(|arc| {
        let c = arc.center;
        let n = arc.normal;
        format!(r#"{{"center":[{},{},{}],"normal":[{},{},{}],"radius":{},"sweep":{}}}"#,
            c.x, c.y, c.z, n.x, n.y, n.z, arc.radius, arc_sweep(arc))
    }).collect();
    let splines: Vec<_> = sketch.wires.iter().filter(|wire| wire.fit.len() >= 3 && wire.arc.is_none() && wire.link.is_none())
        .map(|wire| {
            let samples: Vec<_> = wire.pts.iter().map(|point| format!("[{},{},{}]", point.x, point.y, point.z)).collect();
            let degree = wire.control.map_or("null".to_owned(), |control| control.degree.min((wire.fit.len() - 1).min(255) as u8).to_string());
            format!(r#"{{"degree":{degree},"samples":[{}]}}"#, samples.join(","))
        }).collect();
    format!(r#"{{"name":"{name}","ok":{},"dof":{},"failing":{failing:?},"oversized":{oversized},"oversizedRows":{oversized_rows},"points":[{}],"measurements":[{}],"arcs":[{}],"splines":[{}]}}"#,
        report.ok, report.dof, positions.join(","), measurements.join(","), arcs.join(","), splines.join(","))
}

fn joined_corner() -> String {
    let mut sketch = Sketch::new();
    let a = wire(&mut sketch, &[[0., 0., 0.], [50., 1., 1.]]);
    let b = wire(&mut sketch, &[[50., 1., 1.], [49., 2., 40.]]);
    add(&mut sketch, Kind::Coincident { a: a[1].clone(), b: b[0].clone() });
    fix(&mut sketch, &a[0], [0., 0., 0.]);
    add(&mut sketch, Kind::AlongAxis { line: a[0].wire.clone(), axis: Axis::X });
    add(&mut sketch, Kind::AlongAxis { line: b[0].wire.clone(), axis: Axis::Z });
    observe("fixed-and-joined-corner", &mut sketch, &[a, b].concat())
}

fn far_point_on_line() -> String {
    let mut sketch = Sketch::new();
    let ends = wire(&mut sketch, &[[400000., -300000., 250000.], [700000., 100000., 370000.]]);
    let point = wire(&mut sketch, &[[500000., -200000., 280000.]]);
    fix(&mut sketch, &ends[0], [400000., -300000., 250000.]);
    fix(&mut sketch, &ends[1], [700000., 100000., 370000.]);
    add(&mut sketch, Kind::PointOnLine { p: point[0].clone(), line: ends[0].wire.clone() });
    observe("far-point-on-an-oblique-line", &mut sketch, &[ends, point].concat())
}

fn lengths_and_axes() -> String {
    let mut sketch = Sketch::new();
    let ends = wire(&mut sketch, &[[0., 0., 0.], [3., 4., 0.]]);
    let a = wire(&mut sketch, &[[10., 0., 0.]]);
    let b = wire(&mut sketch, &[[3., 5., 1.]]);
    fix(&mut sketch, &ends[0], [0., 0., 0.]);
    add(&mut sketch, Kind::Distance { a: ends[0].clone(), b: ends[1].clone(), value: 10. });
    fix(&mut sketch, &a[0], [10., 0., 0.]);
    add(&mut sketch, Kind::AxisDistance { a: a[0].clone(), b: b[0].clone(), axis: Axis::X, reversed: true, value: 20. });
    sketch.add_wire_dimension(Kind::Distance { a: a[0].clone(), b: b[0].clone(), value: 1. }, None, true).unwrap();
    observe("driving-lengths-and-reference-distance", &mut sketch, &[ends, a, b].concat())
}

fn plane_relations() -> String {
    let mut sketch = Sketch::new();
    let ends = wire(&mut sketch, &[[0., 0., 0.], [10., 1., 7.]]);
    let on = wire(&mut sketch, &[[3., 4., 5.]]);
    let behind = wire(&mut sketch, &[[1., -2., 3.]]);
    fix(&mut sketch, &ends[0], [0., 0., 0.]);
    add(&mut sketch, Kind::ParallelToPlane { line: ends[0].wire.clone(), plane: OriginPlane::Xy.into() });
    add(&mut sketch, Kind::OnPlane { p: on[0].clone(), plane: OriginPlane::Yz.into() });
    add(&mut sketch, Kind::PlaneDistance { p: behind[0].clone(), plane: OriginPlane::Xz.into(), reversed: true, value: 6. });
    observe("fixed-plane-relations", &mut sketch, &[ends, on, behind].concat())
}

fn angles() -> String {
    let mut sketch = Sketch::new();
    let u = wire(&mut sketch, &[[0., 0., 0.], [10., 0., 0.]]);
    let v = wire(&mut sketch, &[[0., 5., 0.], [10., 5., 0.]]);
    let w = wire(&mut sketch, &[[0., 9., 0.], [0.1, 9., 10.]]);
    for (point, fixed) in [(&u[0], [0., 0., 0.]), (&u[1], [10., 0., 0.]), (&v[0], [0., 5., 0.]), (&w[0], [0., 9., 0.])] {
        fix(&mut sketch, point, fixed);
    }
    add(&mut sketch, Kind::Angle { a: u[0].wire.clone(), b: v[0].wire.clone(),
        a_reversed: true, b_reversed: false, value: PI / 3. });
    add(&mut sketch, Kind::PlaneAngle { line: w[0].wire.clone(), plane: OriginPlane::Xy.into(), reversed: true, value: FRAC_PI_2 });
    observe("directed-line-and-plane-angles", &mut sketch, &[u, v, w].concat())
}

fn line_pair() -> String {
    let mut sketch = Sketch::new();
    let a = wire(&mut sketch, &[[0., 0., 0.], [10., 0., 0.]]);
    let b = wire(&mut sketch, &[[0., 2., 1.], [6., 4., 2.]]);
    fix(&mut sketch, &a[0], [0., 0., 0.]);
    fix(&mut sketch, &a[1], [10., 0., 0.]);
    add(&mut sketch, Kind::Collinear { a: a[0].wire.clone(), b: b[0].wire.clone() });
    add(&mut sketch, Kind::Equal { a: a[0].wire.clone(), b: b[0].wire.clone(), arcs: false });
    observe("collinear-equal-lengths", &mut sketch, &[a, b].concat())
}

fn parallel_and_square() -> String {
    let mut sketch = Sketch::new();
    let a = wire(&mut sketch, &[[0., 0., 0.], [10., 0., 0.]]);
    let b = wire(&mut sketch, &[[0., 2., 1.], [-6., 4., 2.]]);
    let c = wire(&mut sketch, &[[0., 5., 2.], [9., 5., 2.]]);
    fix(&mut sketch, &a[0], [0., 0., 0.]);
    fix(&mut sketch, &a[1], [10., 0., 0.]);
    fix(&mut sketch, &c[0], [0., 5., 2.]);
    add(&mut sketch, Kind::Parallel { a: a[0].wire.clone(), b: b[0].wire.clone() });
    add(&mut sketch, Kind::Perpendicular { a: a[0].wire.clone(), b: c[0].wire.clone() });
    observe("parallel-and-square-spatial-lines", &mut sketch, &[a, b, c].concat())
}

fn independent_failure() -> String {
    let mut sketch = Sketch::new();
    let bad = wire(&mut sketch, &[[0., 0., 0.], [10., 0., 0.]]);
    let good = wire(&mut sketch, &[[20., 0., 0.], [21., 1., 30.]]);
    fix(&mut sketch, &bad[0], [0., 0., 0.]);
    fix(&mut sketch, &bad[1], [0., 10., 0.]);
    add(&mut sketch, Kind::AlongAxis { line: bad[0].wire.clone(), axis: Axis::X });
    add(&mut sketch, Kind::AlongAxis { line: good[0].wire.clone(), axis: Axis::Z });
    observe("independent-component-commits-after-conflict", &mut sketch, &[bad, good].concat())
}

fn conflicting_aliases() -> String {
    let mut sketch = Sketch::new();
    let a = wire(&mut sketch, &[[0., 0., 0.]]);
    let b = wire(&mut sketch, &[[1., 0., 0.]]);
    add(&mut sketch, Kind::Coincident { a: a[0].clone(), b: b[0].clone() });
    fix(&mut sketch, &a[0], [2., 0., 0.]);
    fix(&mut sketch, &b[0], [3., 0., 0.]);
    observe("conflicting-fixed-aliases", &mut sketch, &[a, b].concat())
}

fn collapsed_segment() -> String {
    let mut sketch = Sketch::new();
    let a = wire(&mut sketch, &[[0., 0., 0.], [10., 0., 0.]]);
    let b = wire(&mut sketch, &[[50., 0., 0.], [51., 1., 30.]]);
    fix(&mut sketch, &a[0], [0., 0., 0.]);
    fix(&mut sketch, &a[1], [0., 0., 0.]);
    add(&mut sketch, Kind::AlongAxis { line: b[0].wire.clone(), axis: Axis::Z });
    observe("collapsed-segment-rolls-back", &mut sketch, &[a, b].concat())
}

fn excessive_group() -> String {
    let mut sketch = Sketch::new();
    let mut ends: Vec<Vec<WirePoint>> = Vec::new();
    for index in 0..520 {
        let x = index as f64;
        let line = wire(&mut sketch, &[[x, 0., 0.], [x + 1., 0.1, 0.]]);
        if let Some(previous) = ends.last() {
            add(&mut sketch, Kind::Coincident { a: previous[1].clone(), b: line[0].clone() });
        }
        add(&mut sketch, Kind::AlongAxis { line: line[0].wire.clone(), axis: Axis::X });
        ends.push(line);
    }
    observe("oversized-spatial-group", &mut sketch, &[ends[0][0].clone(), ends.last().unwrap()[1].clone()])
}

fn fixed_ends_radius() -> String {
    let mut sketch = Sketch::new();
    let points = arc(&mut sketch, [[-5., 0., 0.], [0., 5., 0.], [5., 0., 0.]]);
    fix(&mut sketch, &points[0], [-5., 0., 0.]);
    fix(&mut sketch, &points[2], [5., 0., 0.]);
    add(&mut sketch, Kind::Radius { arc: points[0].wire.clone(), value: 8. });
    observe("radius-through-fixed-ends", &mut sketch, &points)
}

fn shared_driving_radius() -> String {
    let mut sketch = Sketch::new();
    let a = arc(&mut sketch, [[0., 0., 0.], [3., 3., 0.], [6., 0., 0.]]);
    let b = arc(&mut sketch, [[0., 20., 0.], [3., 23., 0.], [6., 20., 0.]]);
    for (point, target) in [(&a[0], [0., 0., 0.]), (&a[2], [6., 0., 0.]), (&b[0], [0., 20., 0.]), (&b[2], [6., 20., 0.])] {
        fix(&mut sketch, point, target);
    }
    add(&mut sketch, Kind::Radius { arc: a[0].wire.clone(), value: 5. });
    add(&mut sketch, Kind::Equal { a: a[0].wire.clone(), b: b[0].wire.clone(), arcs: true });
    sketch.add_wire_dimension(Kind::Radius { arc: b[0].wire.clone(), value: 0. }, None, true).unwrap();
    observe("a-driving-radius-moves-two-semicircles", &mut sketch, &[a, b].concat())
}

fn all_radius_points_free() -> String {
    let mut sketch = Sketch::new();
    let a = arc(&mut sketch, [[0., 0., 0.], [3., 3., 0.], [6., 0., 0.]]);
    let b = arc(&mut sketch, [[0., 20., 2.], [5., 20., 7.], [10., 20., 2.]]);
    add(&mut sketch, Kind::Equal { a: a[0].wire.clone(), b: b[0].wire.clone(), arcs: true });
    observe("equal-radius-with-six-free-points", &mut sketch, &[a, b].concat())
}

fn directed_tangent(at_arc_start: bool) -> String {
    let mut sketch = Sketch::new();
    let h = 10. * std::f64::consts::FRAC_1_SQRT_2;
    let shape = if at_arc_start { [[10., 0., 0.], [h, 0., h], [0., 0., 10.]] }
        else { [[10., 0., 0.], [h, h, 0.], [0., 10., 0.]] };
    let a = arc(&mut sketch, shape);
    let ends = if at_arc_start { [[11., 0.5, -8.], shape[0]] }
        else { [shape[2], [8., 10.5, 0.]] };
    let l = wire(&mut sketch, &ends);
    for (point, target) in a.iter().zip(shape) {
        fix(&mut sketch, point, target);
    }
    add(&mut sketch, Kind::Tangent {
        line: l[0].wire.clone(), arc: a[0].wire.clone(),
        line_end: if at_arc_start { 1 } else { 0 }, arc_end: if at_arc_start { 0 } else { 2 },
    });
    let name = if at_arc_start { "line-end-leaves-arc-start" } else { "folded-line-leaves-arc-end" };
    observe(name, &mut sketch, &[a, l].concat())
}

fn point_on_arc_circle(move_arc: bool) -> String {
    let mut sketch = Sketch::new();
    let h = 10. * std::f64::consts::FRAC_1_SQRT_2;
    let shape = [[10., 0., 0.], [h, h, 0.], [0., 10., 0.]];
    let a = arc(&mut sketch, shape);
    let position = [-12., 0., 3.];
    let p = wire(&mut sketch, &[position]);
    if move_arc {
        fix(&mut sketch, &p[0], position);
    } else {
        for (point, target) in a.iter().zip(shape) {
            fix(&mut sketch, point, target);
        }
    }
    add(&mut sketch, Kind::PointOnCurve { p: p[0].clone(), curve: a[0].wire.clone() });
    let name = if move_arc { "moving-arc-circle-through-fixed-point" } else { "point-on-circle-outside-arc-sweep" };
    observe(name, &mut sketch, &[a, p].concat())
}

fn collapsed_arc() -> String {
    let mut sketch = Sketch::new();
    let a = arc(&mut sketch, [[0., 0., 0.], [5., 5., 0.], [10., 0., 0.]]);
    let l = wire(&mut sketch, &[[0., 0., 0.], [10., 0., 0.]]);
    let good = wire(&mut sketch, &[[20., 0., 0.], [21., 1., 30.]]);
    fix(&mut sketch, &l[0], [0., 0., 0.]);
    fix(&mut sketch, &l[1], [10., 0., 0.]);
    add(&mut sketch, Kind::Coincident { a: a[0].clone(), b: l[0].clone() });
    add(&mut sketch, Kind::Coincident { a: a[2].clone(), b: l[1].clone() });
    add(&mut sketch, Kind::PointOnLine { p: a[1].clone(), line: l[0].wire.clone() });
    add(&mut sketch, Kind::AlongAxis { line: good[0].wire.clone(), axis: Axis::Z });
    observe("collapsed-arc-keeps-independent-wire", &mut sketch, &[a, l, good].concat())
}

fn included(sketch: &mut Sketch, samples: Vec<Vec3>, curve: Curve) -> String {
    let source = LinkSource::Edge { body: "Body1".into(), at: samples[0] };
    let link = sketch.add_link_with_wires(LinkKind::Include, source, &[], &[samples]).unwrap();
    sketch.set_link_wire_curves(&link, &[vec![WireCurve { curve, interval: [0., 1.] }]]).unwrap();
    sketch.wires.iter().find(|wire| wire.link.as_deref() == Some(link.as_str())).unwrap().id.clone()
}

fn included_geometry() -> String {
    let mut sketch = Sketch::new();
    let start = [0., 0., 10.];
    let end = [50., 0., 10.];
    let line = included(&mut sketch, vec![position!(start), position!(end)], Curve::Line { start, end });
    let samples = (0..=16).map(|index| {
        let (sin, cos) = (index as f64 * TAU / 16.).sin_cos();
        position!([20. * cos, 20. * sin, 30.])
    }).collect();
    let rim = included(&mut sketch, samples, Curve::Circle {
        frame: Frame { origin: [0., 0., 30.], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] },
        radius: 20.,
    });
    let model_start = sketch.point_operand(&format!("{line}.start")).unwrap();
    let model_end = sketch.point_operand(&format!("{line}.end")).unwrap();
    let a = wire(&mut sketch, &[[1., 2., 12.], [30., 5., 15.]]);
    let q = wire(&mut sketch, &[[3., 25., 31.]]);
    add(&mut sketch, Kind::Coincident { a: a[0].clone(), b: model_start });
    add(&mut sketch, Kind::PointOnLine { p: a[1].clone(), line });
    add(&mut sketch, Kind::PointOnCurve { p: q[0].clone(), curve: rim });
    add(&mut sketch, Kind::Distance { a: model_end, b: a[1].clone(), value: 10. });
    observe("included-edge-end-line-and-circle", &mut sketch, &[a, q].concat())
}

fn planar_geometry(resolved: bool) -> String {
    let mut sketch = Sketch::new();
    sketch.frame = SketchFrame(Some(Plane {
        origin: position!([0., 0., 10.]), x: Vec3::X, y: Vec3::Z,
    }));
    let point = sketch.add_point(Vec2::new(5., 5.), None).unwrap();
    let line = sketch.add_line(Vec2::new(0., 20.), Vec2::new(10., 20.), None, None, None).unwrap();
    let circle = sketch.add_circle(Vec2::new(40., 0.), 8., None, None).unwrap();
    let arc = sketch.add_arc(Vec2::new(70., 0.), Vec2::new(76., 0.), Vec2::new(70., 6.), [None; 3], None).unwrap();
    let point = sketch.point_operand(&sketch.points[point].id).unwrap();
    let line = sketch.curves[line].id.clone();
    let circle = sketch.curves[circle].id.clone();
    let arc = sketch.curves[arc].id.clone();
    let a = wire(&mut sketch, &[[4., 6., 30.], [3., 22., 31.]]);
    let q = wire(&mut sketch, &[[45., 3., 14.]]);
    let r = wire(&mut sketch, &[[62., 5., 9.]]);
    add(&mut sketch, Kind::Coincident { a: a[0].clone(), b: point });
    add(&mut sketch, Kind::PointOnLine { p: a[1].clone(), line });
    add(&mut sketch, Kind::PointOnCurve { p: q[0].clone(), curve: circle });
    add(&mut sketch, Kind::PointOnCurve { p: r[0].clone(), curve: arc });
    if !resolved {
        sketch.frame = SketchFrame(None);
    }
    let name = if resolved { "fixed-planar-point-line-circle-and-arc" } else { "unplaced-planar-references" };
    observe(name, &mut sketch, &[a, q, r].concat())
}

fn model_plane(resolved: bool) -> PlaneOf {
    let origin = position!([0., 0., 5.]);
    let source = LinkSource::Face { body: "Body1".into(), at: origin };
    PlaneOf::Model(Box::new(ModelPlane {
        source, face_name: Some("f1".into()),
        resolved: resolved.then_some(Plane {
            origin, x: Vec3::Y, y: position!([-FRAC_1_SQRT_2, 0., FRAC_1_SQRT_2]),
        }),
        resolved_face: None,
    }))
}

fn resolved_face(resolved: bool) -> String {
    let mut sketch = Sketch::new();
    let p = wire(&mut sketch, &[[10., 0., 10.]]);
    let other = wire(&mut sketch, &[[3., 4., 20.]]);
    add(&mut sketch, Kind::OnPlane { p: p[0].clone(), plane: model_plane(resolved) });
    add(&mut sketch, Kind::OnPlane { p: other[0].clone(), plane: OriginPlane::Xy.into() });
    let name = if resolved { "resolved-component-face-plane" } else { "unresolved-component-face-plane" };
    observe(name, &mut sketch, &[p, other].concat())
}

fn incompatible_world_plane() -> String {
    let mut sketch = Sketch::new();
    let id = sketch.add_drawn_wire_in(&[position!([10., 0., 10.])], WireSpace::World).unwrap();
    let p = WirePoint { wire: id, index: 0 };
    let good = sketch.add_drawn_wire_in(&[position!([3., 4., 20.])], WireSpace::World).unwrap();
    let good = WirePoint { wire: good, index: 0 };
    // This is the solve-time representation of a loaded cross-space plane constraint.
    sketch.wire_constraints.push(WireConstraint {
        id: "loaded-world-plane".into(), kind: Kind::OnPlane { p: p.clone(), plane: model_plane(true) },
        param: None, driven: false, driven_param: None,
    });
    add(&mut sketch, Kind::OnPlane { p: good.clone(), plane: OriginPlane::Xy.into() });
    observe("world-wire-cannot-use-a-component-face-plane", &mut sketch, &[p, good])
}

fn unmeasured_reference_dimension() -> String {
    let mut sketch = Sketch::new();
    let point = wire(&mut sketch, &[[10., 0., 10.]]);
    sketch.add_wire_dimension(Kind::PlaneDistance {
        p: point[0].clone(), plane: model_plane(false), reversed: false, value: 9.,
    }, None, true).unwrap();
    observe("unavailable-driven-plane-distance", &mut sketch, &point)
}

fn reference_anchor_conflict() -> String {
    let mut sketch = Sketch::new();
    sketch.frame = SketchFrame(Some(Plane::XY));
    let anchor = sketch.add_point(Vec2::new(0., 0.), None).unwrap();
    let fixed = sketch.point_operand(&sketch.points[anchor].id).unwrap();
    let a = wire(&mut sketch, &[[0., 0., 0.]]);
    let b = wire(&mut sketch, &[[5., 0., 0.]]);
    let good = wire(&mut sketch, &[[3., 4., 20.]]);
    add(&mut sketch, Kind::Coincident { a: a[0].clone(), b: fixed });
    fix(&mut sketch, &a[0], [0., 0., 0.]);
    add(&mut sketch, Kind::AxisDistance { a: a[0].clone(), b: b[0].clone(), axis: Axis::X, reversed: false, value: 5. });
    add(&mut sketch, Kind::OnPlane { p: good[0].clone(), plane: OriginPlane::Xy.into() });
    sketch.points[anchor].pos.x = 10.;
    observe("shifted-reference-conflicts-with-an-anchor", &mut sketch, &[a, b, good].concat())
}

fn put_at(sketch: &mut Sketch, point: &WirePoint, target: [f64; 3]) {
    let index = sketch.wire_index(&point.wire).unwrap();
    sketch.wires[index].fit[point.index] = position!(target);
}

fn held_joint() -> String {
    let mut sketch = Sketch::new();
    let a = wire(&mut sketch, &[[0., 0., 0.], [10., 0., 0.]]);
    let b = wire(&mut sketch, &[[10., 0., 0.], [10., 0., 10.]]);
    let other = wire(&mut sketch, &[[4., 6., 21.]]);
    add(&mut sketch, Kind::Coincident { a: a[1].clone(), b: b[0].clone() });
    fix(&mut sketch, &a[0], [0., 0., 0.]);
    add(&mut sketch, Kind::AlongAxis { line: b[0].wire.clone(), axis: Axis::Z });
    let joint = b[0].clone();
    put_at(&mut sketch, &joint, [20., 5., 0.]);
    observe_with_hold("temporary-target-moves-a-joined-spatial-wire", &mut sketch, &[a, b, other].concat(), Some(&joint))
}

fn released_target() -> String {
    let mut sketch = Sketch::new();
    let a = wire(&mut sketch, &[[0., 0., 0.], [5., 0., 0.]]);
    fix(&mut sketch, &a[0], [0., 0., 0.]);
    add(&mut sketch, Kind::Distance { a: a[0].clone(), b: a[1].clone(), value: 5. });
    put_at(&mut sketch, &a[1], [0., 0., 8.]);
    observe_with_hold("temporary-target-released-for-a-driving-length", &mut sketch, &a, Some(&a[1]))
}

fn control_wire(sketch: &mut Sketch, controls: &[[f64; 3]], degree: u8) -> Vec<WirePoint> {
    let ctrl: Vec<_> = controls.iter().map(|&point| position!(point)).collect();
    let id = sketch.add_drawn_control_in(&ctrl, degree, WireSpace::Component).unwrap();
    (0..ctrl.len()).map(|index| WirePoint { wire: id.clone(), index }).collect()
}

fn solved_controls(multi_span: bool) -> String {
    let mut sketch = Sketch::new();
    let mut controls = vec![[0., 0., 0.], [10., 20., 5.], [30., 25., -10.], [50., 0., 15.]];
    if multi_span {
        controls.extend([[60., -5., 10.], [80., 1., 3.]]);
    }
    let points = control_wire(&mut sketch, &controls, if multi_span { 3 } else { 7 });
    add(&mut sketch, Kind::OnPlane { p: points[2].clone(), plane: OriginPlane::Xy.into() });
    let name = if multi_span { "rebuild-multi-span-control-wire" } else { "rebuild-control-wire-with-reduced-degree" };
    observe(name, &mut sketch, &points)
}

fn solved_fit_spline(closed: bool) -> String {
    let mut sketch = Sketch::new();
    let mut fit = vec![[0., 0., 0.], [10., 3., 5.], [13., 7., 2.], [6., 12., -3.]];
    if closed {
        fit.push(fit[0]);
    }
    let points = wire(&mut sketch, &fit);
    add(&mut sketch, Kind::OnPlane { p: points[1].clone(), plane: OriginPlane::Xy.into() });
    let name = if closed { "rebuild-closed-fit-wire" } else { "rebuild-open-fit-wire" };
    observe(name, &mut sketch, &points)
}

fn collapsed_controls() -> String {
    let mut sketch = Sketch::new();
    let points = control_wire(&mut sketch, &[[0., 0., 0.], [0., 0., 1.], [4., 1., 2.], [8., 0., 3.]], 3);
    let good = wire(&mut sketch, &[[20., 0., 0.], [21., 1., 30.]]);
    fix(&mut sketch, &points[0], [0., 0., 0.]);
    add(&mut sketch, Kind::OnPlane { p: points[1].clone(), plane: OriginPlane::Xy.into() });
    add(&mut sketch, Kind::AlongAxis { line: good[0].wire.clone(), axis: Axis::Z });
    observe("adjacent-controls-collapse-and-roll-back", &mut sketch, &[points, good].concat())
}

fn fit_samples_leave_range() -> String {
    let mut sketch = Sketch::new();
    let limit = 1e9;
    let points = wire(&mut sketch, &[[limit - 10., 0., 0.], [limit - 2., 10., 0.], [limit - 2., 20., 0.], [limit - 10., 30., 0.]]);
    fix(&mut sketch, &points[1], [limit - 0.1, 10., 0.]);
    fix(&mut sketch, &points[2], [limit - 0.1, 20., 0.]);
    observe("fit-wire-samples-exceed-spatial-range", &mut sketch, &points)
}

fn main() {
    let cases = [joined_corner(), far_point_on_line(), lengths_and_axes(), plane_relations(), angles(),
        line_pair(), parallel_and_square(), independent_failure(), conflicting_aliases(), collapsed_segment(), excessive_group(),
        fixed_ends_radius(), shared_driving_radius(), all_radius_points_free(), directed_tangent(false), directed_tangent(true),
        point_on_arc_circle(false), point_on_arc_circle(true), collapsed_arc(), included_geometry(),
        planar_geometry(true), planar_geometry(false), resolved_face(true), resolved_face(false),
        incompatible_world_plane(), reference_anchor_conflict(), unmeasured_reference_dimension(), held_joint(), released_target(),
        solved_controls(false), solved_controls(true), solved_fit_spline(false), solved_fit_spline(true),
        collapsed_controls(), fit_samples_leave_range()];
    println!("[{}]", cases.join(","));
}
