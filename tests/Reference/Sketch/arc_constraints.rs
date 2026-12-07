use std::f64::consts::FRAC_PI_2;

use solidcraft_sketch::{ConstraintKind, CurveKind, Sketch, measure_dimension, solve};

type Point = (f64, f64, bool);
type Relation = (&'static str, f64);

struct Case {
    name: &'static str,
    points: [Point; 3],
    fixed: bool,
    constraints: &'static [Relation],
}

const CASES: &[Case] = &[
    Case {
        name: "intrinsic-arc-end-radius",
        points: [(0.0, 0.0, true), (5.0, 0.0, true), (0.0, 4.0, false)],
        fixed: false,
        constraints: &[],
    },
    Case {
        name: "fixed-long-counterclockwise-arc",
        points: [(0.0, 0.0, false), (10.0, 0.0, false), (0.0, -10.0, false)],
        fixed: true,
        constraints: &[],
    },
    Case {
        name: "arc-diameter-drives-both-radial-handles",
        points: [(0.0, 0.0, true), (3.0, 0.0, false), (0.0, 3.0, false)],
        fixed: false,
        constraints: &[("Diameter", 10.0)],
    },
    Case {
        name: "signed-sweep-rebinds-the-stored-span",
        points: [(0.0, 0.0, true), (10.0, 0.0, true), (0.0, -10.0, false)],
        fixed: false,
        constraints: &[("Sweep", -FRAC_PI_2)],
    },
    Case {
        name: "conflicting-sweep-restores-original-span",
        points: [(0.0, 0.0, false), (10.0, 0.0, false), (0.0, 10.0, false)],
        fixed: true,
        constraints: &[("Sweep", -FRAC_PI_2)],
    },
    Case {
        name: "length-drives-the-arc-end",
        points: [(0.0, 0.0, true), (5.0, 0.0, true), (3.0, 4.0, false)],
        fixed: false,
        constraints: &[("Length", 5.0 * FRAC_PI_2)],
    },
    Case {
        name: "half-circle-radius-fixes-off-chord-freedom",
        points: [(0.0, 0.0, false), (10.0, 0.0, true), (-10.0, 0.0, true)],
        fixed: false,
        constraints: &[("Radius", 10.0)],
    },
    Case {
        name: "half-circle-can-drive-a-longer-radius",
        points: [(0.0, 0.0, false), (10.0, 0.0, true), (-10.0, 0.0, true)],
        fixed: false,
        constraints: &[("Radius", 12.0)],
    },
    Case {
        name: "zero-radius-dimension",
        points: [(0.0, 0.0, true), (5.0, 0.0, false), (0.0, 5.0, false)],
        fixed: false,
        constraints: &[("Radius", 0.0)],
    },
    Case {
        name: "coincident-end-directions",
        points: [(0.0, 0.0, true), (5.0, 0.0, true), (5.0, 0.0, true)],
        fixed: false,
        constraints: &[],
    },
];

fn capture(case: &Case) -> String {
    let mut sketch = Sketch::new();
    let origin = sketch.point(0).expect("native sketch origin");
    let points = case.points.map(|(x, y, fixed)| {
        let mut position = origin;
        position.x = x;
        position.y = y;
        let id = sketch.add_point(position, None).expect("valid fixture point");
        sketch.points[id].fixed = fixed;
        id
    });
    let [center, start, end] = points;
    let position = |point| sketch.point(point).expect("valid arc operand");
    let arc = sketch.add_arc(position(center), position(start), position(end),
        [Some(center), Some(start), Some(end)], None).expect("valid fixture arc");
    sketch.curves[arc].fixed = case.fixed;
    let kind = |name, value| match name {
        "Radius" => ConstraintKind::Radius { c: arc, value },
        "Diameter" => ConstraintKind::Diameter { c: arc, value },
        "Sweep" => ConstraintKind::ArcSweep { c: arc, value },
        "Length" => ConstraintKind::ArcLength { c: arc, value },
        _ => panic!("unknown fixture arc dimension {name}"),
    };
    for &(name, value) in case.constraints {
        sketch.add_constraint(kind(name, value), None).expect("valid fixture dimension");
    }
    let report = solve(&mut sketch);
    let freedom = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let CurveKind::Arc { c, a, b } = sketch.curves[arc].kind else { unreachable!("arc survives solving") };
    let relative = |point| points.iter().position(|&id| id == point).expect("arc binding survives solving");
    let measured = ["Radius", "Diameter", "Sweep", "Length"].map(|name| {
        measure_dimension(&sketch, &kind(name, 0.0)).expect("finite fixture measurement").to_string()
    }).join(",");
    let inputs = case.points.map(|(x, y, fixed)| {
        format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)
    }).join(",");
    let output = points.map(|id| {
        let point = sketch.point(id).expect("point survives solving");
        format!("[{},{}]", point.x, point.y)
    }).join(",");
    let constraints: Vec<_> = case.constraints.iter().map(|&(name, value)| {
        format!(r#"{{"kind":"{name}","arc":0,"value":{value}}}"#)
    }).collect();

    format!(
        concat!(
            r#"{{"name":"{}","points":[{}],"isFixed":{},"constraints":[{}],"degreesOfFreedom":{},"positions":[{}],"#,
            r#""binding":{{"center":{},"start":{},"end":{},"isReversed":{},"isFixed":{}}},"dimensions":[{}]}}"#
        ),
        case.name, inputs, case.fixed, constraints.join(","), freedom, output,
        relative(c), relative(a), relative(b), sketch.curves[arc].reversed, case.fixed, measured,
    )
}

fn main() {
    let cases: Vec<_> = CASES.iter().map(capture).collect();
    println!("[{}]", cases.join(","));
}
