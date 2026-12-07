use solidcraft_sketch::{ConstraintKind, CurveKind, Sketch, solve};

type Point = (f64, f64, bool);
type Axis = (&'static str, usize, usize);

#[derive(Clone, Copy)]
enum Curve {
    Segment(usize, usize),
    Ellipse(usize, usize, f64),
    Circle(usize, f64, bool),
    Arc(usize, usize, usize),
    Conic(usize, usize, usize),
    Control([usize; 3]),
    Fit([usize; 3]),
}

struct Case {
    name: &'static str,
    points: &'static [Point],
    curves: [Curve; 2],
    alignment: &'static [Axis],
}

use Curve::*;

const ARCH: Case = Case {
    name: "",
    points: &[(-4.0, 0.0, true), (0.0, 8.0, true), (4.0, 0.0, true),
              (-5.0, 6.0, false), (6.0, 6.0, false), (-5.0, -10.0, true), (6.0, -10.0, true)],
    curves: [Conic(0, 1, 2), Segment(3, 4)],
    alignment: &[("Horizontal", 3, 4), ("Vertical", 3, 5), ("Vertical", 4, 6)],
};

const CASES: &[Case] = &[
    Case { name: "unbound-tangent-line-to-a-conic-interior", ..ARCH },
    Case {
        name: "unbound-tangent-line-to-a-fit-spline-at-a-knot",
        points: &[(-4.0, 0.0, true), (0.0, 5.0, true), (4.0, 0.0, true),
                  (-5.0, 7.0, false), (6.0, 7.0, false), (-5.0, -10.0, true), (6.0, -10.0, true)],
        curves: [Segment(3, 4), Fit([0, 1, 2])],
        ..ARCH
    },
    Case {
        name: "unbound-tangency-drives-a-spline-control",
        points: &[(-4.0, 0.0, true), (0.0, 6.0, false), (4.0, 0.0, true),
                  (-5.0, 4.0, true), (6.0, 4.0, true), (0.0, -10.0, true)],
        curves: [Control([0, 1, 2]), Segment(3, 4)],
        alignment: &[("Vertical", 1, 5)],
        ..ARCH
    },
    Case {
        name: "unbound-tangent-line-to-an-ellipse",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true),
                  (-5.0, 3.0, false), (6.0, 3.0, false), (-5.0, -10.0, true), (6.0, -10.0, true)],
        curves: [Ellipse(0, 1, 2.0), Segment(2, 3)],
        alignment: &[("Horizontal", 2, 3), ("Vertical", 2, 4), ("Vertical", 3, 5)],
        ..ARCH
    },
    Case {
        name: "unbound-circle-touches-an-ellipse-externally",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (7.0, 0.0, false)],
        curves: [Ellipse(0, 1, 2.0), Circle(2, 1.0, false)],
        alignment: &[("Horizontal", 0, 2)],
        ..ARCH
    },
    Case {
        name: "unbound-circle-touches-an-ellipse-internally",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (0.0, 0.8, false)],
        curves: [Circle(2, 1.0, false), Ellipse(0, 1, 2.0)],
        alignment: &[("Vertical", 0, 2)],
        ..ARCH
    },
    Case {
        name: "unbound-conic-touches-an-arcs-supporting-circle",
        points: &[(-4.0, 0.0, true), (0.0, 8.0, true), (4.0, 0.0, true),
                  (0.0, 6.0, true), (2.0, 6.0, true), (0.0, 8.0, true)],
        curves: [Conic(0, 1, 2), Arc(3, 4, 5)],
        alignment: &[],
        ..ARCH
    },
    Case {
        name: "unbound-tangent-at-an-open-end",
        points: &[(0.0, 0.0, true), (2.0, 0.0, true), (4.0, 2.0, true), (-6.0, 0.0, true), (7.0, 0.0, true)],
        alignment: &[],
        ..ARCH
    },
    Case {
        name: "unbound-fixed-line-crossing-is-rejected",
        points: &[(-4.0, 0.0, true), (0.0, 8.0, true), (4.0, 0.0, true), (0.0, -6.0, true), (0.0, 6.0, true)],
        alignment: &[],
        ..ARCH
    },
    Case {
        name: "unbound-intersecting-circle-and-ellipse-are-rejected",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (0.0, 0.0, true)],
        curves: [Ellipse(0, 1, 2.0), Circle(2, 3.0, true)],
        alignment: &[],
        ..ARCH
    },
    Case {
        name: "unbound-conic-contact-drives-a-spline-control",
        points: &[(-4.0, 0.0, true), (0.0, 8.0, true), (4.0, 0.0, true),
                  (-5.0, 9.0, true), (0.0, 3.0, false), (5.0, 9.0, true), (0.0, 10.0, true)],
        curves: [Conic(0, 1, 2), Control([3, 4, 5])],
        alignment: &[("Vertical", 4, 6)],
        ..ARCH
    },
    Case {
        name: "unbound-fit-spline-touches-an-ellipse",
        points: &[(-6.0, 8.0, true), (0.0, 4.0, true), (6.0, 8.0, true),
                  (0.0, 2.0, true), (5.0, 2.0, true)],
        curves: [Fit([0, 1, 2]), Ellipse(3, 4, 2.0)],
        alignment: &[],
        ..ARCH
    },
    Case {
        name: "unbound-closed-ellipses-touch-externally",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (8.0, 0.0, true), (11.0, 0.0, true)],
        curves: [Ellipse(2, 3, 1.0), Ellipse(0, 1, 2.0)],
        alignment: &[],
        ..ARCH
    },
    Case {
        name: "unbound-two-free-form-endpoints-touch",
        points: &[(0.0, 0.0, true), (2.0, 0.0, true), (4.0, 2.0, true),
                  (-4.0, 2.0, true), (-2.0, 0.0, true), (0.0, 0.0, true)],
        curves: [Conic(0, 1, 2), Control([3, 4, 5])],
        alignment: &[],
        ..ARCH
    },
    Case {
        name: "unbound-parallel-separated-endpoints-are-rejected",
        points: &[(0.0, 0.0, true), (2.0, 0.0, true), (4.0, 2.0, true),
                  (-5.0, 2.0, true), (-3.0, 0.0, true), (-1.0, 0.0, true)],
        curves: [Conic(0, 1, 2), Control([3, 4, 5])],
        alignment: &[],
        ..ARCH
    },
    Case {
        name: "unbound-a-crossing-spline-and-conic-are-rejected",
        points: &[(-4.0, 0.0, true), (0.0, 8.0, true), (4.0, 0.0, true),
                  (0.0, -5.0, true), (0.0, 2.0, true), (0.0, 9.0, true)],
        curves: [Conic(0, 1, 2), Control([3, 4, 5])],
        alignment: &[],
        ..ARCH
    },
];

fn array(items: impl IntoIterator<Item = String>) -> String {
    format!("[{}]", items.into_iter().collect::<Vec<_>>().join(","))
}

fn capture(case: &Case) -> String {
    let mut sketch = Sketch::new();
    let points: Vec<_> = case.points.iter().map(|&(x, y, fixed)| {
        let mut p = sketch.point(0).unwrap();
        p.x = x;
        p.y = y;
        let id = sketch.add_point(p, None).unwrap();
        sketch.points[id].fixed = fixed;
        id
    }).collect();
    let [a, b] = case.curves.map(|shape| {
        let kind = match shape {
            Segment(start, end) => CurveKind::Line { a: points[start], b: points[end] },
            Ellipse(center, tip, r) => CurveKind::Ellipse { c: points[center], m: points[tip], r },
            Circle(center, r, _) => CurveKind::Circle { c: points[center], r },
            Arc(center, start, end) => CurveKind::Arc { c: points[center], a: points[start], b: points[end] },
            Conic(start, apex, end) => CurveKind::Conic { a: points[start], b: points[end], apex: points[apex], rho: 0.5 },
            Control(ids) | Fit(ids) => CurveKind::Spline {
                pts: ids.into_iter().map(|index| points[index]).collect(), control: matches!(shape, Control(_)),
                degree: if matches!(shape, Control(_)) { 2 } else { 3 },
                periodic: false, nurbs: None, handles: vec![],
            },
        };
        let id = sketch.add_curve(kind, None).unwrap();
        sketch.curves[id].fixed = matches!(shape, Ellipse(..) | Circle(_, _, true));
        if let Circle(_, radius, false) = shape {
            sketch.add_constraint(ConstraintKind::Radius { c: id, value: radius }, None).unwrap();
        }
        id
    });
    for &(kind, a, b) in case.alignment {
        let (p, q) = (points[a], points[b]);
        let relation = if kind == "Horizontal" { ConstraintKind::HorizontalPoints { p, q } } else { ConstraintKind::VerticalPoints { p, q } };
        sketch.add_constraint(relation, None).unwrap();
    }
    sketch.add_constraint(ConstraintKind::Tangent { a, b }, None).unwrap();
    let report = solve(&mut sketch);
    let dof = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let input = array(case.points.iter().map(|&(x, y, fixed)| format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)));
    let positions = array(points.iter().map(|&id| {
        let p = sketch.point(id).unwrap();
        format!("[{},{}]", p.x, p.y)
    }));
    let curves = array(case.curves.into_iter().map(|shape| {
        let (kind, ids, radius, fixed) = match shape {
            Segment(start, end) => ("Segment", vec![start, end], 0.0, false),
            Ellipse(center, tip, r) => ("Ellipse", vec![center, tip], r, true),
            Circle(center, r, fixed) => ("Circle", vec![center], r, fixed),
            Arc(center, start, end) => ("Arc", vec![center, start, end], 0.0, false),
            Conic(start, apex, end) => ("Conic", vec![start, apex, end], 0.0, false),
            Control(ids) => ("ControlSpline", ids.to_vec(), 0.0, false),
            Fit(ids) => ("FitSpline", ids.to_vec(), 0.0, false),
        };
        let ids = array(ids.iter().map(ToString::to_string));
        format!(r#"{{"kind":"{kind}","indices":{ids},"radius":{radius},"isFixed":{fixed}}}"#)
    }));
    let alignment = array(case.alignment.iter().map(|&(kind, first, second)|
        format!(r#"{{"kind":"{kind}","first":{first},"second":{second}}}"#)));
    format!(r#"{{"name":"{}","points":{input},"curves":{curves},"alignment":{alignment},"degreesOfFreedom":{dof},"positions":{positions}}}"#, case.name)
}

fn main() {
    println!("{}", array(CASES.iter().map(capture)));
}
