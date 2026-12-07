use solidcraft_sketch::{ConstraintKind, Sketch, measure_dimension, solve};

type Point = (f64, f64, bool);
type Relation = (&'static str, usize, usize, f64);

struct Case {
    name: &'static str,
    points: &'static [Point],
    constraints: &'static [Relation],
}

const CASES: &[Case] = &[
    Case {
        name: "free-horizontal",
        points: &[(0.0, 0.0, false), (10.0, 1.0, false)],
        constraints: &[("Horizontal", 0, 1, 0.0)],
    },
    Case {
        name: "free-vertical",
        points: &[(0.0, 0.0, false), (10.0, 1.0, false)],
        constraints: &[("Vertical", 0, 1, 0.0)],
    },
    Case {
        name: "free-coincidence",
        points: &[(2.0, 3.0, false), (4.0, 7.0, false)],
        constraints: &[("Coincident", 0, 1, 0.0)],
    },
    Case {
        name: "fixed-coincidence",
        points: &[(2.0, 3.0, true), (4.0, 7.0, false)],
        constraints: &[("Coincident", 0, 1, 0.0)],
    },
    Case {
        name: "connected-anchor",
        points: &[(2.0, 3.0, true), (4.0, 5.0, false), (6.0, 7.0, false), (-4.0, 8.0, false)],
        constraints: &[
            ("Coincident", 0, 1, 0.0),
            ("Horizontal", 1, 2, 0.0),
            ("Vertical", 1, 2, 0.0),
            ("Vertical", 2, 0, 0.0),
        ],
    },
    Case {
        name: "conflicting-anchors",
        points: &[(1.0, 2.0, true), (3.0, 4.0, false), (5.0, 6.0, true), (8.0, 9.0, false)],
        constraints: &[("Horizontal", 0, 1, 0.0), ("Horizontal", 1, 2, 0.0), ("Vertical", 0, 3, 0.0)],
    },
    Case {
        name: "free-distance",
        points: &[(1.0, 2.0, false), (4.0, 6.0, false)],
        constraints: &[("Distance", 0, 1, 10.0)],
    },
    Case {
        name: "distance-on-horizontal",
        points: &[(2.0, 3.0, true), (4.0, 3.0, false)],
        constraints: &[("Horizontal", 0, 1, 0.0), ("Distance", 0, 1, 7.0)],
    },
    Case {
        name: "coupled-distances",
        points: &[(0.0, 0.0, true), (6.0, 0.0, true), (3.0, 3.0, false)],
        constraints: &[("Distance", 0, 2, 5.0), ("Distance", 1, 2, 5.0)],
    },
    Case {
        name: "zero-distance",
        points: &[(2.0, 3.0, false), (2.0, 3.0, false)],
        constraints: &[("Distance", 0, 1, 0.0)],
    },
    Case {
        name: "conflicting-fixed-distance",
        points: &[(0.0, 0.0, true), (3.0, 4.0, true), (2.0, 7.0, false)],
        constraints: &[("Distance", 0, 1, 8.0), ("Vertical", 0, 2, 0.0)],
    },
    Case {
        name: "free-negative-x-distance",
        points: &[(6.0, 1.0, false), (2.0, 7.0, false)],
        constraints: &[("DistanceX", 0, 1, 8.0)],
    },
    Case {
        name: "collapsed-y-distance",
        points: &[(2.0, 3.0, true), (7.0, 3.0, false)],
        constraints: &[("DistanceY", 0, 1, 6.0)],
    },
    Case {
        name: "zero-x-distance",
        points: &[(2.0, 3.0, true), (4.0, 7.0, false)],
        constraints: &[("DistanceX", 0, 1, 0.0)],
    },
    Case {
        name: "zero-y-distance",
        points: &[(2.0, 3.0, true), (4.0, 7.0, false)],
        constraints: &[("DistanceY", 0, 1, 0.0)],
    },
    Case {
        name: "coupled-axis-and-euclidean-distances",
        points: &[(0.0, 0.0, true), (2.5, -3.5, false)],
        constraints: &[("DistanceX", 0, 1, 3.0), ("Distance", 0, 1, 5.0)],
    },
];

type Segment = (usize, usize);
type SegmentRelation = (&'static str, usize, f64);

struct SegmentCase {
    points_and_relations: Case,
    segments: &'static [Segment],
    constraints: &'static [SegmentRelation],
}

const SEGMENT_CASES: &[SegmentCase] = &[
    SegmentCase {
        points_and_relations: Case {
            name: "horizontal-segment-with-length",
            points: &[(0.0, 0.0, true), (4.0, 1.0, false)],
            constraints: &[],
        },
        segments: &[(0, 1)],
        constraints: &[("Horizontal", 0, 0.0), ("Length", 0, 5.0)],
    },
    SegmentCase {
        points_and_relations: Case {
            name: "segments-share-the-moving-end",
            points: &[(0.0, 0.0, true), (2.0, 1.0, false), (3.0, 3.5, false)],
            constraints: &[],
        },
        segments: &[(0, 1), (1, 2)],
        constraints: &[("Horizontal", 0, 0.0), ("Vertical", 1, 0.0), ("Length", 0, 3.0), ("Length", 1, 4.0)],
    },
    SegmentCase {
        points_and_relations: Case {
            name: "zero-segment-length",
            points: &[(0.0, 0.0, true), (10.0, 0.0, false)],
            constraints: &[],
        },
        segments: &[(0, 1)],
        constraints: &[("Length", 0, 0.0)],
    },
    SegmentCase {
        points_and_relations: Case {
            name: "segment-length-measured-after-point-solve",
            points: &[(0.0, 0.0, true), (1.0, 1.0, false)],
            constraints: &[("DistanceX", 0, 1, 3.0)],
        },
        segments: &[(0, 1)],
        constraints: &[],
    },
    SegmentCase {
        points_and_relations: Case {
            name: "conflicting-fixed-segment-length",
            points: &[(0.0, 0.0, true), (3.0, 4.0, true)],
            constraints: &[],
        },
        segments: &[(0, 1)],
        constraints: &[("Length", 0, 6.0)],
    },
    SegmentCase {
        points_and_relations: Case {
            name: "free-segment-length",
            points: &[(1.0, 2.0, false), (4.0, 6.0, false)],
            constraints: &[],
        },
        segments: &[(0, 1)],
        constraints: &[("Length", 0, 10.0)],
    },
    SegmentCase {
        points_and_relations: Case {
            name: "positive-segment-length-from-collapsed-endpoints",
            points: &[(0.0, 0.0, true), (0.0, 0.0, false)],
            constraints: &[],
        },
        segments: &[(0, 1)],
        constraints: &[("Length", 0, 5.0)],
    },
];

fn capture(case: &Case, segments: &[Segment], segment_constraints: &[SegmentRelation]) -> String {
    let mut sketch = Sketch::new();
    let origin = sketch.point(0).expect("the native sketch has an origin");
    let points: Vec<_> = case.points.iter().map(|&(x, y, fixed)| {
        let mut position = origin;
        position.x = x;
        position.y = y;
        let id = sketch.add_point(position, None).expect("valid fixture point");
        sketch.points[id].fixed = fixed;
        id
    }).collect();

    for &(kind, first, second, value) in case.constraints {
        let (p, q) = (points[first], points[second]);
        let constraint = match kind {
            "Coincident" => ConstraintKind::Coincident { p, q },
            "Horizontal" => ConstraintKind::HorizontalPoints { p, q },
            "Vertical" => ConstraintKind::VerticalPoints { p, q },
            "Distance" => ConstraintKind::Distance { p, q, value },
            "DistanceX" => ConstraintKind::DistanceX { p, q, value },
            "DistanceY" => ConstraintKind::DistanceY { p, q, value },
            _ => panic!("unknown fixture relation {kind}"),
        };
        sketch.add_constraint(constraint, None).expect("valid fixture relation");
    }

    let lines: Vec<_> = segments.iter().map(|&(start, end)| {
        sketch.add_line_pts(points[start], points[end], None).expect("valid segment endpoints")
    }).collect();
    for &(kind, segment, value) in segment_constraints {
        let l = lines[segment];
        let relation = match kind {
            "Horizontal" => ConstraintKind::Horizontal { l },
            "Vertical" => ConstraintKind::Vertical { l },
            "Length" => ConstraintKind::Length { l, value },
            _ => panic!("unknown fixture segment relation {kind}"),
        };
        sketch.add_constraint(relation, None).expect("valid segment relation");
    }

    let report = solve(&mut sketch);
    let freedom = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let inputs: Vec<_> = case.points.iter().map(|&(x, y, fixed)| {
        format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)
    }).collect();
    let constraints: Vec<_> = case.constraints.iter().map(|&(kind, first, second, value)| {
        format!(r#"{{"kind":"{kind}","first":{first},"second":{second},"value":{value}}}"#)
    }).collect();
    let positions: Vec<_> = points.iter().map(|&id| {
        let point = sketch.point(id).expect("point survives solving");
        format!("[{},{}]", point.x, point.y)
    }).collect();

    let segment_data = if segments.is_empty() {
        String::new()
    } else {
        let bindings: Vec<_> = segments.iter().map(|&(start, end)| {
            format!(r#"{{"start":{start},"end":{end}}}"#)
        }).collect();
        let relations: Vec<_> = segment_constraints.iter().map(|&(kind, segment, value)| {
            format!(r#"{{"kind":"{kind}","segment":{segment},"value":{value}}}"#)
        }).collect();
        let lengths: Vec<_> = lines.iter().map(|&l| {
            measure_dimension(&sketch, &ConstraintKind::Length { l, value: 0.0 })
                .expect("valid segment length").to_string()
        }).collect();
        format!(
            r#","segments":[{}],"segmentConstraints":[{}],"segmentLengths":[{}]"#,
            bindings.join(","),
            relations.join(","),
            lengths.join(","),
        )
    };

    format!(
        r#"{{"name":"{}","points":[{}],"constraints":[{}],"degreesOfFreedom":{},"positions":[{}]{segment_data}}}"#,
        case.name,
        inputs.join(","),
        constraints.join(","),
        freedom,
        positions.join(","),
    )
}

fn main() {
    let cases: Vec<_> = CASES.iter().map(|case| capture(case, &[], &[]))
        .chain(SEGMENT_CASES.iter().map(|case| capture(&case.points_and_relations, case.segments, case.constraints)))
        .collect();
    println!("[{}]", cases.join(","));
}
