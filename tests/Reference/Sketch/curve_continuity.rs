use solidcraft_sketch::{ConstraintKind, CurveKind, Sketch, solve};

type Point = (f64, f64, bool);

#[derive(Clone, Copy)]
enum Curve {
    Segment(usize, usize),
    Circle(usize, f64),
    Arc(usize, usize, usize),
    Conic(usize, usize, usize),
    Control(&'static [usize]),
    Fit(&'static [usize], &'static [usize]),
}

struct Case {
    name: &'static str,
    points: &'static [Point],
    curves: [Curve; 2],
    vertical: Option<(usize, usize)>,
    horizontal: Option<(usize, usize)>,
    coincidence: Option<(usize, usize)>,
    attachment: Option<(usize, usize)>,
    smooth: bool,
}

use Curve::*;

const BASE: Case = Case {
    name: "",
    points: &[(0.0, 0.0, true), (-4.0, 0.0, true), (2.0, 1.0, false), (4.0, 3.0, true), (2.0, 8.0, true)],
    curves: [Segment(1, 0), Conic(0, 2, 3)],
    vertical: None, horizontal: None, coincidence: None, attachment: None, smooth: false,
};

const CASES: &[Case] = &[
    Case { name: "shared-conic-end-and-line-drive-the-apex", vertical: Some((2, 4)), ..BASE },
    Case {
        name: "coincident-endpoints-locate-the-conic-tangent",
        points: &[(0.0, 0.0, true), (-4.0, 0.0, true), (2.0, 1.0, false), (4.0, 3.0, true),
                  (2.0, 8.0, true), (0.0, 0.0, false)],
        curves: [Conic(5, 2, 3), Segment(1, 0)],
        coincidence: Some((0, 5)), vertical: Some((2, 4)), ..BASE
    },
    Case {
        name: "on-curve-relation-assigns-a-circle-contact",
        points: &[(0.0, 0.0, true), (1.0, 0.0, true), (1.4, 2.0, false), (3.0, 4.0, true), (5.0, 2.0, true)],
        curves: [Circle(0, 1.0), Conic(1, 2, 3)],
        horizontal: Some((2, 4)), attachment: Some((1, 0)), ..BASE
    },
    Case {
        name: "line-and-control-spline-share-an-endpoint",
        curves: [Segment(1, 0), Control(&[0, 2, 3])],
        vertical: Some((2, 4)), ..BASE
    },
    Case {
        name: "line-and-fit-spline-drive-the-shared-tangent-handle",
        points: &[(0.0, 0.0, true), (-4.0, 0.0, true), (1.3, 1.1, false), (4.0, 3.0, true),
                  (1.3, 8.0, true), (3.0, 2.0, true)],
        curves: [Segment(1, 0), Fit(&[0, 3], &[2, 5])],
        vertical: Some((2, 4)), ..BASE
    },
    Case {
        name: "smooth-conics-match-a-nonzero-curvature",
        points: &[(-4.0, 2.0, true), (-2.0, 0.0, true), (0.0, 0.0, true),
                  (2.4, 0.5, false), (4.0, 2.0, true)],
        curves: [Conic(0, 1, 2), Conic(2, 3, 4)], smooth: true, ..BASE
    },
    Case {
        name: "smooth-fit-and-conic-match-curvature-at-the-join",
        points: &[(-4.0, 2.0, true), (-8.0 / 3.0, 2.0 / 3.0, true), (0.0, 0.0, true),
                  (2.4, 0.5, false), (4.0, 2.0, true), (-4.0 / 3.0, 0.0, true)],
        curves: [Fit(&[0, 2], &[1, 5]), Conic(2, 3, 4)], smooth: true, ..BASE
    },
    Case {
        name: "smooth-conics-reject-opposite-curvature",
        points: &[(-4.0, 2.0, true), (-2.0, 0.0, true), (0.0, 0.0, true),
                  (2.0, 0.0, true), (4.0, -2.0, true)],
        curves: [Conic(0, 1, 2), Conic(2, 3, 4)], smooth: true, ..BASE
    },
    Case {
        name: "smooth-round-spans-match-the-same-center-and-radius",
        points: &[(0.0, 0.0, true), (2.0, 0.0, true), (0.0, 2.0, true), (-2.0, 0.0, true)],
        curves: [Arc(0, 1, 2), Arc(0, 2, 3)], smooth: true, ..BASE
    },
    Case {
        name: "shared-point-with-crossing-directions-is-not-tangent",
        points: &[(0.0, 0.0, true), (-4.0, 0.0, true), (2.0, 1.0, true), (4.0, 3.0, true)],
        ..BASE
    },
];

fn array(items: impl IntoIterator<Item = String>) -> String {
    format!("[{}]", items.into_iter().collect::<Vec<_>>().join(","))
}

fn capture(case: &Case) -> String {
    let mut sketch = Sketch::new();
    let ids: Vec<_> = case.points.iter().map(|&(x, y, fixed)| {
        let mut p = sketch.point(0).unwrap();
        p.x = x;
        p.y = y;
        let id = sketch.add_point(p, None).unwrap();
        sketch.points[id].fixed = fixed;
        id
    }).collect();
    let [first, second] = case.curves.map(|curve| {
        let kind = match curve {
            Segment(a, b) => CurveKind::Line { a: ids[a], b: ids[b] },
            Circle(c, r) => CurveKind::Circle { c: ids[c], r },
            Arc(c, a, b) => CurveKind::Arc { c: ids[c], a: ids[a], b: ids[b] },
            Conic(a, apex, b) => CurveKind::Conic { a: ids[a], apex: ids[apex], b: ids[b], rho: 0.5 },
            Control(points) | Fit(points, _) => CurveKind::Spline {
                pts: points.iter().map(|&index| ids[index]).collect(), degree: if matches!(curve, Control(_)) { 2 } else { 3 },
                control: matches!(curve, Control(_)), periodic: false, nurbs: None,
                handles: match curve { Fit(_, handles) => handles.iter().map(|&index| ids[index]).collect(), _ => vec![] },
            },
        };
        let id = sketch.add_curve(kind, None).unwrap();
        if matches!(curve, Circle(_, _)) {
            sketch.curves[id].fixed = true;
        }
        id
    });
    if let Some((a, b)) = case.vertical {
        sketch.add_constraint(ConstraintKind::VerticalPoints { p: ids[a], q: ids[b] }, None).unwrap();
    }
    if let Some((a, b)) = case.horizontal {
        sketch.add_constraint(ConstraintKind::HorizontalPoints { p: ids[a], q: ids[b] }, None).unwrap();
    }
    if let Some((a, b)) = case.coincidence {
        sketch.add_constraint(ConstraintKind::Coincident { p: ids[a], q: ids[b] }, None).unwrap();
    }
    if let Some((p, c)) = case.attachment {
        sketch.add_constraint(ConstraintKind::PointOnCurve { p: ids[p], c: [first, second][c] }, None).unwrap();
    }
    let pair = if case.smooth { ConstraintKind::Smooth { a: first, b: second } } else { ConstraintKind::Tangent { a: first, b: second } };
    sketch.add_constraint(pair, None).unwrap();
    let report = solve(&mut sketch);
    let dof = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let inputs = array(case.points.iter().map(|&(x, y, fixed)| format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)));
    let positions = array(ids.iter().map(|&id| {
        let at = sketch.point(id).unwrap();
        format!("[{},{}]", at.x, at.y)
    }));
    let empty = "[]";
    let curves = array(case.curves.into_iter().map(|curve| {
        let (kind, indices, handles, radius) = match curve {
            Segment(a, b) => ("Segment", format!("[{a},{b}]"), empty.to_owned(), 0.0),
            Circle(c, r) => ("Circle", format!("[{c}]"), empty.to_owned(), r),
            Arc(c, a, b) => ("Arc", format!("[{c},{a},{b}]"), empty.to_owned(), 0.0),
            Conic(a, c, b) => ("Conic", format!("[{a},{c},{b}]"), empty.to_owned(), 0.0),
            Control(p) => ("ControlSpline", array(p.iter().map(ToString::to_string)), empty.to_owned(), 0.0),
            Fit(p, h) => ("FitSpline", array(p.iter().map(ToString::to_string)), array(h.iter().map(ToString::to_string)), 0.0),
        };
        format!(r#"{{"kind":"{kind}","indices":{indices},"handles":{handles},"radius":{radius}}}"#)
    }));
    let optional = |pair: Option<(usize, usize)>| pair.map_or("null".to_owned(), |(a, b)| format!("[{a},{b}]"));
    format!(concat!(r#"{{"name":"{}","points":{},"curves":{},"vertical":{},"horizontal":{},"coincidence":{},"#,
        r#""attachment":{},"smooth":{},"degreesOfFreedom":{},"positions":{}}}"#),
        case.name, inputs, curves, optional(case.vertical), optional(case.horizontal), optional(case.coincidence),
        optional(case.attachment), case.smooth, dof, positions)
}

fn main() {
    println!("{}", array(CASES.iter().map(capture)));
}
