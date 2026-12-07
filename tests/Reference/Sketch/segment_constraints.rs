use std::f64::consts::{FRAC_PI_2, FRAC_PI_6, PI, TAU};

use solidcraft_sketch::{ConstraintKind, Sketch, measure_dimension, solve};

type Point = (f64, f64, bool);
type Segment = (usize, usize);
type Unary = (&'static str, usize, f64);
type Pair = (&'static str, usize, usize, f64, bool);
type Symmetry = (usize, usize, usize);

struct Case {
    name: &'static str,
    points: &'static [Point],
    segments: &'static [Segment],
    constraints: &'static [Unary],
    relations: &'static [Pair],
}

const CASES: &[Case] = &[
    Case {
        name: "axis-angle-with-length",
        points: &[(0.0, 0.0, true), (4.0, 3.0, false)],
        segments: &[(0, 1)],
        constraints: &[("Angle", 0, -FRAC_PI_6), ("Length", 0, 5.0)],
        relations: &[],
    },
    Case {
        name: "axis-angle-moves-through-the-wrapped-branch",
        points: &[(0.0, 0.0, true), (-4.0, 0.1, false)],
        segments: &[(0, 1)],
        constraints: &[("Angle", 0, 3.0 * FRAC_PI_2), ("Length", 0, 5.0)],
        relations: &[],
    },
    Case {
        name: "opposite-axis-angle-start",
        points: &[(0.0, 0.0, true), (-5.0, 0.0, false)],
        segments: &[(0, 1)],
        constraints: &[("Angle", 0, 0.0), ("Length", 0, 5.0)],
        relations: &[],
    },
    Case {
        name: "included-angle-measured-from-the-opposite-direction",
        points: &[(0.0, 0.0, true), (8.0, 0.0, true), (2.0, 0.0, true), (3.0, -4.0, false)],
        segments: &[(0, 1), (2, 3)],
        constraints: &[("Length", 1, 5.0)],
        relations: &[("Angle", 0, 1, FRAC_PI_2, true)],
    },
    Case {
        name: "parallel-preserves-the-opposite-branch",
        points: &[(0.0, 0.0, true), (8.0, 0.0, true), (7.0, 2.0, true), (4.0, 3.0, false)],
        segments: &[(0, 1), (2, 3)],
        constraints: &[("Length", 1, 4.0)],
        relations: &[("Parallel", 0, 1, 0.0, false)],
    },
    Case {
        name: "perpendicular-and-typed-length",
        points: &[(0.0, 0.0, true), (8.0, 0.0, true), (4.0, 1.0, true), (5.0, 4.0, false)],
        segments: &[(0, 1), (2, 3)],
        constraints: &[("Length", 1, 4.0)],
        relations: &[("Perpendicular", 0, 1, 0.0, false)],
    },
    Case {
        name: "collinear-moves-both-endpoints",
        points: &[(0.0, 0.0, true), (8.0, 0.0, true), (2.0, 3.0, false), (5.0, 1.0, false)],
        segments: &[(0, 1), (2, 3)],
        constraints: &[],
        relations: &[("Collinear", 0, 1, 0.0, false)],
    },
    Case {
        name: "equal-length-keeps-direction-free",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (2.0, 3.0, true), (2.0, 7.0, false)],
        segments: &[(0, 1), (2, 3)],
        constraints: &[],
        relations: &[("EqualLength", 0, 1, 0.0, false)],
    },
    Case {
        name: "locked-noncollinear-segments-conflict",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (2.0, 3.0, true), (5.0, 4.0, true)],
        segments: &[(0, 1), (2, 3)],
        constraints: &[],
        relations: &[("Collinear", 0, 1, 0.0, false)],
    },
    Case {
        name: "parallel-with-a-collapsed-second-segment",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (2.0, 3.0, true), (2.0, 3.0, false)],
        segments: &[(0, 1), (2, 3)],
        constraints: &[],
        relations: &[("Parallel", 0, 1, 0.0, false)],
    },
    Case {
        name: "included-angle-with-a-short-reference",
        points: &[(0.0, 0.0, true), (1e-6, 0.0, true), (1.0, 1.0, true), (2.0, 5.0, false)],
        segments: &[(0, 1), (2, 3)],
        constraints: &[("Length", 1, 5.0)],
        relations: &[("Angle", 0, 1, FRAC_PI_2, false)],
    },
    Case {
        name: "fully-constrained-rectangle",
        points: &[(0.0, 0.0, true), (4.0, 0.2, false), (4.1, 2.9, false), (0.1, 3.0, false)],
        segments: &[(0, 1), (1, 2), (2, 3), (3, 0)],
        constraints: &[("Angle", 0, 0.0), ("Length", 0, 4.0), ("Length", 1, 3.0)],
        relations: &[
            ("Parallel", 0, 2, 0.0, false),
            ("Parallel", 1, 3, 0.0, false),
            ("Perpendicular", 0, 1, 0.0, false),
        ],
    },
];

const MIRROR_SEGMENTS: &[Segment] = &[(0, 1), (2, 3), (4, 5)];
const SYMMETRIES: &[(Case, Symmetry)] = &[
    (Case {
        name: "mirror-rotates-a-free-line-without-shortening-it",
        points: &[(-4.0, 1.0, true), (-1.0, 5.0, true), (0.5, 0.5, false), (4.0, 1.5, false),
                  (0.0, -2.0, true), (0.0, 5.0, true)],
        segments: MIRROR_SEGMENTS,
        constraints: &[],
        relations: &[],
    }, (0, 1, 2)),
    (Case {
        name: "mirror-keeps-the-length-about-an-anchored-end",
        points: &[(-4.0, 1.0, true), (-1.0, 5.0, true), (0.5, 2.0, false), (4.0, 1.0, true),
                  (0.0, -2.0, true), (0.0, 5.0, true)],
        segments: MIRROR_SEGMENTS,
        constraints: &[],
        relations: &[],
    }, (0, 1, 2)),
    (Case {
        name: "a-driving-length-overrides-the-authored-length",
        points: &[(-4.0, 1.0, true), (-1.0, 5.0, true), (0.5, 2.0, false), (4.0, 1.0, true),
                  (0.0, -2.0, true), (0.0, 5.0, true)],
        segments: MIRROR_SEGMENTS,
        constraints: &[("Length", 1, 7.0)],
        relations: &[],
    }, (0, 1, 2)),
    (Case {
        name: "two-fixed-mirrored-lines-set-the-axis-direction",
        points: &[(-1.0, 2.0, true), (-3.0, 5.0, true), (3.0, 2.0, true), (5.0, 5.0, true),
                  (1.0, 1.0, true), (1.3, 7.0, false)],
        segments: MIRROR_SEGMENTS,
        constraints: &[("Length", 2, 6.0)],
        relations: &[],
    }, (0, 1, 2)),
    (Case {
        name: "incompatible-fixed-mirror-lines-fail-atomically",
        points: &[(-4.0, 1.0, true), (-1.0, 5.0, true), (4.0, 1.0, true), (1.0, 6.0, true),
                  (0.0, -2.0, true), (0.0, 5.0, true)],
        segments: MIRROR_SEGMENTS,
        constraints: &[],
        relations: &[],
    }, (0, 1, 2)),
];

const SHORT_REFERENCES: &[Case] = &[
    Case {
        name: "small-horizontal-reference-holds-an-included-angle",
        points: &[(0.0, 0.0, true), (6.36e-8, 0.0, false), (12.0, 10.0, false)],
        segments: &[(0, 1), (0, 2)],
        constraints: &[("Horizontal", 0, 0.0), ("Length", 1, 12.0)],
        relations: &[("Angle", 0, 1, FRAC_PI_6, false)],
    },
    Case {
        name: "small-vertical-reference-holds-an-included-angle",
        points: &[(25.0, -17.0, true), (25.0, -17.0 + 6.36e-8, false), (15.0, -5.0, false)],
        segments: &[(0, 1), (0, 2)],
        constraints: &[("Vertical", 0, 0.0), ("Length", 1, 12.0)],
        relations: &[("Angle", 0, 1, FRAC_PI_6, false)],
    },
];

fn capture(case: &Case, symmetry: Option<Symmetry>, infinite_reference: bool) -> String {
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

    let lines: Vec<_> = case.segments.iter().map(|&(a, b)| {
        sketch.add_line_pts(points[a], points[b], None).expect("valid fixture segment")
    }).collect();
    if infinite_reference {
        sketch.curves[lines[0]].infinite = true;
        sketch.curves[lines[0]].construction = true;
    }
    for &(kind, segment, value) in case.constraints {
        let l = lines[segment];
        let constraint = match kind {
            "Length" => ConstraintKind::Length { l, value },
            "Angle" => ConstraintKind::LineAngle { l, value },
            "Horizontal" => ConstraintKind::Horizontal { l },
            "Vertical" => ConstraintKind::Vertical { l },
            _ => panic!("unknown fixture dimension {kind}"),
        };
        sketch.add_constraint(constraint, None).expect("valid fixture dimension");
    }
    for &(kind, first, second, value, flip) in case.relations {
        let (a, b) = (lines[first], lines[second]);
        let constraint = match kind {
            "Parallel" => ConstraintKind::Parallel { a, b },
            "Perpendicular" => ConstraintKind::Perpendicular { a, b },
            "Collinear" => ConstraintKind::Collinear { a, b },
            "EqualLength" => ConstraintKind::Equal { a, b },
            "Angle" => ConstraintKind::Angle { a, b, value, flip },
            _ => panic!("unknown fixture relation {kind}"),
        };
        sketch.add_constraint(constraint, None).expect("valid fixture relation");
    }
    if let Some((first, second, axis)) = symmetry {
        let (a, b, l) = (lines[first], lines[second], lines[axis]);
        sketch.add_constraint(ConstraintKind::SymmetricLines { a, b, l }, None).expect("valid line symmetry");
    }

    let report = solve(&mut sketch);
    let freedom = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let inputs: Vec<_> = case.points.iter().map(|&(x, y, fixed)| {
        format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)
    }).collect();
    let segments: Vec<_> = case.segments.iter().map(|&(start, end)| {
        format!(r#"{{"start":{start},"end":{end}}}"#)
    }).collect();
    let constraints: Vec<_> = case.constraints.iter().map(|&(kind, segment, value)| {
        format!(r#"{{"kind":"{kind}","segment":{segment},"value":{value}}}"#)
    }).collect();
    let mut relations: Vec<_> = case.relations.iter().map(|&(kind, first, second, value, flip)| {
        format!(r#"{{"kind":"{kind}","first":{first},"second":{second},"value":{value},"flip":{flip}}}"#)
    }).collect();
    if let Some((first, second, axis)) = symmetry {
        relations.push(format!(r#"{{"kind":"Symmetric","first":{first},"second":{second},"axis":{axis}}}"#));
    }
    let positions: Vec<_> = points.iter().map(|&id| {
        let point = sketch.point(id).expect("point survives solving");
        format!("[{},{}]", point.x, point.y)
    }).collect();
    let axis_angles: Vec<_> = lines.iter().map(|&l| {
        measure_dimension(&sketch, &ConstraintKind::LineAngle { l, value: TAU })
            .expect("finite fixture angle").to_string()
    }).collect();
    let included_angles = if let [a, b] = lines[..] {
        [false, true].map(|flip| {
            measure_dimension(&sketch, &ConstraintKind::Angle { a, b, value: PI, flip })
                .expect("finite fixture angle").to_string()
        }).join(",")
    } else {
        String::new()
    };

    format!(
        concat!(
            r#"{{"name":"{}","points":[{}],"segments":[{}],"constraints":[{}],"relations":[{}],"#,
            r#""degreesOfFreedom":{},"positions":[{}],"axisAngles":[{}],"includedAngles":[{}]}}"#
        ),
        case.name, inputs.join(","), segments.join(","), constraints.join(","), relations.join(","),
        freedom, positions.join(","), axis_angles.join(","), included_angles,
    )
}

fn main() {
    let mut cases: Vec<_> = CASES.iter().map(|case| capture(case, None, false)).collect();
    cases.extend(SYMMETRIES.iter().map(|(case, symmetry)| capture(case, Some(*symmetry), false)));
    cases.extend(SHORT_REFERENCES.iter().map(|case| capture(case, None, true)));
    println!("[{}]", cases.join(","));
}
