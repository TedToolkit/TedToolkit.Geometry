use solidcraft_sketch::{ConstraintKind, Sketch, measure_dimension, point_along, solve};

type Point = (f64, f64, bool);
type Circle = (usize, f64, bool);
type Arc = (usize, usize, usize);
type PointRelation = (&'static str, usize, bool, usize, f64, bool);
type CircleRelation = (&'static str, usize, i32, f64);

struct Case {
    name: &'static str,
    points: &'static [Point],
    circles: &'static [Circle],
    arcs: &'static [Arc],
    relations: &'static [PointRelation],
    dimensions: &'static [CircleRelation],
}

const CASES: &[Case] = &[
    Case {
        name: "fixed-point-drives-free-circle-radius",
        points: &[(1.0, 2.0, true), (4.0, 6.0, true)],
        circles: &[(0, 2.0, false)],
        arcs: &[],
        relations: &[("OnCurve", 1, false, 0, 0.0, false)],
        dimensions: &[],
    },
    Case {
        name: "point-follows-driven-radius",
        points: &[(1.0, 2.0, true), (4.0, 2.0, false)],
        circles: &[(0, 2.0, false)],
        arcs: &[],
        relations: &[("OnCurve", 1, false, 0, 0.0, false)],
        dimensions: &[("Radius", 0, -1, 5.0)],
    },
    Case {
        name: "inside-gap-drives-free-radius",
        points: &[(1.0, 2.0, true), (4.0, 2.0, true)],
        circles: &[(0, 1.0, false)],
        arcs: &[],
        relations: &[("RoundDistance", 1, false, 0, 2.0, true)],
        dimensions: &[],
    },
    Case {
        name: "outside-gap-from-a-fixed-circle",
        points: &[(1.0, 2.0, false), (6.0, 2.0, false)],
        circles: &[(0, 4.0, true)],
        arcs: &[],
        relations: &[("RoundDistance", 1, false, 0, 3.0, false)],
        dimensions: &[],
    },
    Case {
        name: "point-at-one-quarter-of-a-circle",
        points: &[(1.0, 2.0, true), (4.0, 3.0, false)],
        circles: &[(0, 2.0, false)],
        arcs: &[],
        relations: &[("PointAlong", 1, false, 0, 0.25, false)],
        dimensions: &[("Diameter", 0, -1, 10.0)],
    },
    Case {
        name: "fixed-fractional-point-drives-free-radius",
        points: &[(1.0, 2.0, true), (-4.0, 2.0, true)],
        circles: &[(0, 3.0, false)],
        arcs: &[],
        relations: &[("PointAlong", 1, false, 0, 0.5, false)],
        dimensions: &[],
    },
    Case {
        name: "point-drives-the-radius-shared-by-two-circles",
        points: &[(0.0, 0.0, true), (10.0, 3.0, true), (5.0, 0.0, true)],
        circles: &[(0, 3.0, false), (1, 4.0, false)],
        arcs: &[],
        relations: &[("OnCurve", 2, false, 0, 0.0, false)],
        dimensions: &[("EqualRadius", 0, 1, 0.0)],
    },
    Case {
        name: "inside-gap-from-the-circle-supporting-an-arc",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (0.0, 5.0, true), (-3.0, 0.0, false)],
        circles: &[],
        arcs: &[(0, 1, 2)],
        relations: &[("RoundDistance", 3, true, 0, 1.0, true)],
        dimensions: &[],
    },
    Case {
        name: "conflicting-point-attachments-retain-both-authored-radii",
        points: &[(0.0, 0.0, true), (3.0, 0.0, true), (0.0, 5.0, true), (10.0, 3.0, true)],
        circles: &[(0, 2.0, false), (3, 4.0, false)],
        arcs: &[],
        relations: &[("OnCurve", 1, false, 0, 0.0, false), ("OnCurve", 2, false, 0, 0.0, false)],
        dimensions: &[("Radius", 1, -1, 6.0)],
    },
    Case {
        name: "outside-gap-requires-negative-radius",
        points: &[(0.0, 0.0, true), (1.0, 0.0, true)],
        circles: &[(0, 2.0, false)],
        arcs: &[],
        relations: &[("RoundDistance", 1, false, 0, 3.0, false)],
        dimensions: &[],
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
    let circles: Vec<_> = case.circles.iter().map(|&(c, radius, fixed)| {
        let center = sketch.point(points[c]).expect("circle center position");
        let id = sketch.add_circle(center, radius, Some(points[c]), None).expect("valid circle");
        sketch.curves[id].fixed = fixed;
        id
    }).collect();
    let arcs: Vec<_> = case.arcs.iter().map(|&(c, a, b)| {
        let [c, a, b] = [points[c], points[a], points[b]];
        let at = |id| sketch.point(id).expect("arc point position");
        sketch.add_arc(at(c), at(a), at(b), [Some(c), Some(a), Some(b)], None).expect("valid arc")
    }).collect();

    for &(kind, first, second, value) in case.dimensions {
        let c = circles[first];
        let constraint = match kind {
            "Radius" => ConstraintKind::Radius { c, value },
            "Diameter" => ConstraintKind::Diameter { c, value },
            "EqualRadius" => ConstraintKind::Equal { a: c, b: circles[second as usize] },
            _ => panic!("unknown dimension {kind}"),
        };
        sketch.add_constraint(constraint, None).expect("valid fixture dimension");
    }
    for &(kind, point, on_arc, index, value, inside) in case.relations {
        let p = points[point];
        let c = if on_arc { arcs[index] } else { circles[index] };
        let constraint = match kind {
            "OnCurve" => ConstraintKind::PointOnCurve { p, c },
            "RoundDistance" => ConstraintKind::PointCircleDistance { p, c, value, inside },
            "PointAlong" => ConstraintKind::PointAlong { p, c, at: value },
            _ => panic!("unknown relation {kind}"),
        };
        sketch.add_constraint(constraint, None).expect("valid fixture relation");
    }

    let report = solve(&mut sketch);
    let freedom = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let point_inputs: Vec<_> = case.points.iter().map(|&(x, y, fixed)| {
        format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)
    }).collect();
    let circle_inputs: Vec<_> = case.circles.iter().map(|&(center, radius, fixed)| {
        format!(r#"{{"center":{center},"radius":{radius},"isFixed":{fixed}}}"#)
    }).collect();
    let arc_inputs: Vec<_> = case.arcs.iter().map(|&(center, start, end)| {
        format!(r#"{{"center":{center},"start":{start},"end":{end}}}"#)
    }).collect();
    let dimensions: Vec<_> = case.dimensions.iter().map(|&(kind, first, second, value)| {
        format!(r#"{{"kind":"{kind}","first":{first},"second":{second},"value":{value}}}"#)
    }).collect();
    let relations: Vec<_> = case.relations.iter().map(|&(kind, point, on_arc, index, value, inside)| {
        let curve_kind = if on_arc { "Arc" } else { "Circle" };
        format!(r#"{{"kind":"{kind}","point":{point},"curve":{{"kind":"{curve_kind}","index":{index}}},"value":{value},"inside":{inside}}}"#)
    }).collect();
    let positions: Vec<_> = points.iter().map(|&id| {
        let point = sketch.point(id).expect("point survives solving");
        format!("[{},{}]", point.x, point.y)
    }).collect();
    let radii: Vec<_> = circles.iter().map(|&c| {
        measure_dimension(&sketch, &ConstraintKind::Radius { c, value: 0.0 }).expect("valid measured radius").to_string()
    }).collect();
    let (_, point, on_arc, index, _, inside) = case.relations[0];
    let c = if on_arc { arcs[index] } else { circles[index] };
    let gap = measure_dimension(&sketch, &ConstraintKind::PointCircleDistance { p: points[point], c, value: 0.0, inside })
        .expect("valid measured gap");
    let quarter = point_along(&sketch, c, 0.25).expect("valid measured position");

    format!(
        concat!(
            r#"{{"name":"{}","points":[{}],"circles":[{}],"arcs":[{}],"dimensions":[{}],"relations":[{}],"#,
            r#""degreesOfFreedom":{},"positions":[{}],"radii":[{}],"gap":{},"quarter":[{},{}]}}"#
        ),
        case.name, point_inputs.join(","), circle_inputs.join(","), arc_inputs.join(","), dimensions.join(","),
        relations.join(","), freedom, positions.join(","), radii.join(","), gap, quarter.x, quarter.y,
    )
}

fn main() {
    let cases: Vec<_> = CASES.iter().map(capture).collect();
    println!("[{}]", cases.join(","));
}
