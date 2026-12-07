use solidcraft_sketch::{ConstraintKind, Sketch, measure_dimension, point_along, solve};

type Point = (f64, f64, bool);
type Relation = (&'static str, usize, i32, f64);

#[derive(Clone, Copy)]
enum Curve {
    Segment(usize, usize),
    Arc(usize, usize, usize, bool),
}

struct Case {
    name: &'static str,
    points: &'static [Point],
    curve: Curve,
    relations: &'static [Relation],
}

const CASES: &[Case] = &[
    Case {
        name: "point-on-a-finite-segments-supporting-line",
        points: &[(0.0, 0.0, true), (4.0, 0.0, true), (8.0, 3.0, false)],
        curve: Curve::Segment(0, 1),
        relations: &[("OnCurve", 2, -1, 0.0)],
    },
    Case {
        name: "distance-keeps-the-negative-side",
        points: &[(0.0, 0.0, true), (4.0, 0.0, true), (2.0, -3.0, false)],
        curve: Curve::Segment(0, 1),
        relations: &[("LineDistance", 2, -1, 5.0)],
    },
    Case {
        name: "positive-line-distance-opens-from-the-axis",
        points: &[(0.0, 0.0, true), (4.0, 0.0, true), (2.0, 0.0, false)],
        curve: Curve::Segment(0, 1),
        relations: &[("LineDistance", 2, -1, 5.0)],
    },
    Case {
        name: "zero-distance-keeps-the-point-on-the-axis",
        points: &[(0.0, 0.0, true), (4.0, 0.0, true), (2.0, 3.0, false)],
        curve: Curve::Segment(0, 1),
        relations: &[("LineDistance", 2, -1, 0.0)],
    },
    Case {
        name: "linear-diameter-measures-twice-the-gap",
        points: &[(0.0, 0.0, true), (4.0, 0.0, true), (2.0, 3.0, false)],
        curve: Curve::Segment(0, 1),
        relations: &[("LinearDiameter", 2, -1, 10.0)],
    },
    Case {
        name: "segment-midpoint",
        points: &[(0.0, 0.0, true), (4.0, 8.0, true), (2.0, 1.0, false)],
        curve: Curve::Segment(0, 1),
        relations: &[("Midpoint", 2, -1, 0.0)],
    },
    Case {
        name: "point-at-quarter-of-a-segment",
        points: &[(0.0, 0.0, true), (4.0, 8.0, true), (2.0, 1.0, false)],
        curve: Curve::Segment(0, 1),
        relations: &[("PointAlong", 2, -1, 0.25)],
    },
    Case {
        name: "point-symmetry-about-a-fixed-axis",
        points: &[(1.0, 0.0, true), (1.0, 5.0, true), (-2.0, 1.0, true), (2.0, 3.0, false)],
        curve: Curve::Segment(0, 1),
        relations: &[("Symmetric", 2, 3, 0.0)],
    },
    Case {
        name: "point-on-the-circle-supporting-an-arc",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (0.0, 5.0, true), (-3.0, 0.0, false)],
        curve: Curve::Arc(0, 1, 2, false),
        relations: &[("OnCurve", 3, -1, 0.0)],
    },
    Case {
        name: "midpoint-of-a-long-arc",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (0.0, -5.0, true), (-2.0, 2.0, false)],
        curve: Curve::Arc(0, 1, 2, false),
        relations: &[("Midpoint", 3, -1, 0.0)],
    },
    Case {
        name: "fraction-measures-the-stored-span-of-a-reversed-arc",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (0.0, 5.0, true), (3.0, 2.0, false)],
        curve: Curve::Arc(0, 1, 2, true),
        relations: &[("PointAlong", 3, -1, 0.25)],
    },
    Case {
        name: "fixed-midpoint-drives-the-free-arc-end",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (2.0, 4.0, false),
            (3.5355339059327378, 3.5355339059327378, true)],
        curve: Curve::Arc(0, 1, 2, false),
        relations: &[("Midpoint", 3, -1, 0.0)],
    },
    Case {
        name: "locked-point-off-the-line-is-a-conflict",
        points: &[(0.0, 0.0, true), (4.0, 0.0, true), (2.0, 3.0, true)],
        curve: Curve::Segment(0, 1),
        relations: &[("OnCurve", 2, -1, 0.0)],
    },
    Case {
        name: "fixed-midpoint-opens-a-collapsed-segment",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (2.0, 3.0, true)],
        curve: Curve::Segment(0, 1),
        relations: &[("Midpoint", 2, -1, 0.0)],
    },
];

fn capture(case: &Case) -> String {
    let mut sketch = Sketch::new();
    let origin = sketch.point(0).expect("native sketch origin");
    let points: Vec<_> = case.points.iter().map(|&(x, y, fixed)| {
        let mut at = origin;
        at.x = x;
        at.y = y;
        let id = sketch.add_point(at, None).expect("valid fixture point");
        sketch.points[id].fixed = fixed;
        id
    }).collect();
    let (curve, curve_kind, binding) = match case.curve {
        Curve::Segment(start, end) => {
            let curve = sketch.add_line_pts(points[start], points[end], None).expect("valid segment");
            (curve, "Segment", format!(r#"{{"start":{start},"end":{end}}}"#))
        }
        Curve::Arc(center, start, end, reversed) => {
            let (c, a, b) = (points[center], points[start], points[end]);
            let at = |id| sketch.point(id).expect("valid arc point");
            let curve = sketch.add_arc(at(c), at(a), at(b), [Some(c), Some(a), Some(b)], None).expect("valid arc");
            sketch.curves[curve].reversed = reversed;
            (curve, "Arc", format!(r#"{{"center":{center},"start":{start},"end":{end},"isReversed":{reversed}}}"#))
        }
    };
    for &(kind, point, other, value) in case.relations {
        let p = points[point];
        let constraint = match kind {
            "OnCurve" => ConstraintKind::PointOnCurve { p, c: curve },
            "PointAlong" => ConstraintKind::PointAlong { p, c: curve, at: value },
            "Midpoint" => ConstraintKind::Midpoint { p, l: curve },
            "LineDistance" => ConstraintKind::PointLineDistance { p, l: curve, value },
            "LinearDiameter" => ConstraintKind::LinearDiameter { p, l: curve, value },
            "Symmetric" => ConstraintKind::Symmetric { p, q: points[other as usize], l: curve },
            _ => panic!("unknown fixture point and curve relation {kind}"),
        };
        sketch.add_constraint(constraint, None).expect("valid fixture relation");
    }

    let report = solve(&mut sketch);
    let freedom = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let inputs: Vec<_> = case.points.iter().map(|&(x, y, fixed)| {
        format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)
    }).collect();
    let positions: Vec<_> = points.iter().map(|&id| {
        let point = sketch.point(id).expect("point survives solving");
        format!("[{},{}]", point.x, point.y)
    }).collect();
    let relations: Vec<_> = case.relations.iter().map(|&(kind, point, other, value)| {
        format!(r#"{{"kind":"{kind}","point":{point},"curve":{{"kind":"{curve_kind}","index":0}},"otherPoint":{other},"value":{value}}}"#)
    }).collect();
    let quarter = point_along(&sketch, curve, 0.25).expect("finite point along fixture curve");
    let gap = if curve_kind == "Segment" {
        measure_dimension(&sketch, &ConstraintKind::PointLineDistance { p: points[2], l: curve, value: 0.0 })
            .expect("finite line distance").to_string()
    } else {
        "null".to_owned()
    };

    format!(
        concat!(
            r#"{{"name":"{}","points":[{}],"curveKind":"{}","binding":{},"relations":[{}],"#,
            r#""degreesOfFreedom":{},"positions":[{}],"quarter":[{},{}],"lineDistance":{}}}"#
        ),
        case.name, inputs.join(","), curve_kind, binding, relations.join(","),
        freedom, positions.join(","), quarter.x, quarter.y, gap,
    )
}

fn main() {
    let cases: Vec<_> = CASES.iter().map(capture).collect();
    println!("[{}]", cases.join(","));
}
