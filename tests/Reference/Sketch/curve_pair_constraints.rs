use solidcraft_sketch::{ConstraintKind, Sketch, TwoCircles, measure_dimension, solve};

#[derive(Clone, Copy)]
enum Curve {
    Segment(usize),
    Circle(usize),
    Arc(usize),
}

impl Curve {
    fn json(self) -> String {
        let (kind, index) = match self {
            Self::Segment(index) => ("Segment", index),
            Self::Circle(index) => ("Circle", index),
            Self::Arc(index) => ("Arc", index),
        };
        format!(r#"{{"kind":"{kind}","index":{index}}}"#)
    }
}

use Curve::{Arc, Circle, Segment};

type Point = (f64, f64, bool);
type Pair = (&'static str, Curve, Curve, f64, bool, &'static str);
type PointRelation = (&'static str, usize, usize);

struct Case {
    name: &'static str,
    points: &'static [Point],
    segments: &'static [(usize, usize)],
    circles: &'static [(usize, f64, bool)],
    arcs: &'static [(usize, usize, usize)],
    point_relations: &'static [PointRelation],
    attachments: &'static [(usize, Curve)],
    radii: &'static [(Curve, f64)],
    point_distances: &'static [(usize, usize, f64)],
    pairs: &'static [Pair],
    measure: Pair,
}

const fn line_gap(value: f64, inside: bool, round: Curve) -> Pair {
    ("LineRoundDistance", Segment(0), round, value, inside, "Apart")
}

const fn round_gap(value: f64, mode: &'static str) -> Pair {
    ("RoundDistance", Circle(0), Circle(1), value, false, mode)
}

const LINE: Case = Case {
    name: "",
    points: &[(-4.0, 0.0, true), (4.0, 0.0, true), (0.0, 6.0, true)],
    segments: &[(0, 1)],
    circles: &[(2, 2.0, false)],
    arcs: &[],
    point_relations: &[],
    attachments: &[],
    radii: &[],
    point_distances: &[],
    pairs: &[],
    measure: line_gap(0.0, false, Circle(0)),
};

const ROUNDS: Case = Case {
    name: "",
    points: &[(0.0, 0.0, true), (10.0, 0.0, true)],
    segments: &[],
    circles: &[(0, 3.0, true), (1, 1.0, false)],
    arcs: &[],
    point_relations: &[],
    attachments: &[],
    radii: &[],
    point_distances: &[],
    pairs: &[],
    measure: round_gap(0.0, "Apart"),
};

const INDIRECT_ROUNDS: Case = Case {
    points: &[(0.0, 0.0, false), (0.0, 0.0, false), (10.0, 0.0, false), (0.0, 10.0, false),
              (-4.0, 0.0, true), (14.0, 0.0, true), (0.0, -4.0, true), (0.0, 14.0, true),
              (10.0, -4.0, true), (10.0, 4.0, true), (-4.0, 10.0, true), (4.0, 10.0, true)],
    segments: &[(4, 5), (6, 7), (8, 9), (10, 11)],
    circles: &[(0, 2.0, false), (1, 1.0, false)],
    attachments: &[(0, Segment(0)), (0, Segment(1)), (2, Segment(0)), (2, Segment(2)),
                   (3, Segment(1)), (3, Segment(3))],
    radii: &[(Circle(0), 2.0), (Circle(1), 1.0)],
    pairs: &[round_gap(std::f64::consts::SQRT_2 * 10.0 - 3.0, "Apart")],
    ..ROUNDS
};

const CASES: &[Case] = &[
    Case {
        name: "outside-line-gap-drives-free-circle-radius",
        pairs: &[line_gap(2.0, false, Circle(0))],
        ..LINE
    },
    Case {
        name: "inside-line-gap-with-reversed-operands",
        points: &[(-4.0, 0.0, true), (4.0, 0.0, true), (0.0, 3.0, true)],
        pairs: &[("LineRoundDistance", Circle(0), Segment(0), 2.0, true, "Apart")],
        measure: line_gap(0.0, true, Circle(0)),
        ..LINE
    },
    Case {
        name: "line-gap-rotates-the-segment",
        points: &[(-2.0, 0.0, true), (2.0, 0.2, false), (0.0, 5.0, true), (2.0, 4.0, true)],
        circles: &[(2, 2.0, true)],
        point_relations: &[("Vertical", 1, 3)],
        pairs: &[line_gap(2.0, false, Circle(0))],
        ..LINE
    },
    Case {
        name: "gap-to-the-line-extending-a-segment-and-an-arc",
        points: &[(-4.0, 0.0, true), (4.0, 0.0, true), (9.0, 6.0, true),
                  (11.0, 6.0, false), (9.0, 8.0, false)],
        circles: &[],
        arcs: &[(2, 3, 4)],
        point_relations: &[("Horizontal", 2, 3), ("Vertical", 2, 4)],
        pairs: &[line_gap(2.0, false, Arc(0))],
        measure: line_gap(0.0, false, Arc(0)),
        ..LINE
    },
    Case {
        name: "separated-round-gap",
        pairs: &[round_gap(2.0, "Apart")],
        ..ROUNDS
    },
    Case {
        name: "crossing-round-gap",
        points: &[(0.0, 0.0, true), (6.0, 0.0, true)],
        circles: &[(0, 4.0, true), (1, 2.5, false)],
        pairs: &[round_gap(1.0, "Crossing")],
        measure: round_gap(0.0, "Crossing"),
        ..ROUNDS
    },
    Case {
        name: "nested-round-gap",
        points: &[(0.0, 0.0, true), (2.0, 0.0, true)],
        circles: &[(0, 8.0, true), (1, 4.0, false)],
        pairs: &[round_gap(1.0, "Nested")],
        measure: round_gap(0.0, "Nested"),
        ..ROUNDS
    },
    Case {
        name: "contact-free-line-tangency",
        pairs: &[("Tangent", Segment(0), Circle(0), 0.0, false, "Apart")],
        ..LINE
    },
    Case {
        name: "contact-free-external-tangency",
        pairs: &[("Tangent", Circle(0), Circle(1), 0.0, false, "Apart")],
        ..ROUNDS
    },
    Case {
        name: "contact-free-internal-tangency",
        points: &[(0.0, 0.0, true), (2.0, 0.0, true)],
        circles: &[(0, 5.0, true), (1, 2.8, false)],
        pairs: &[("Tangent", Circle(0), Circle(1), 0.0, false, "Apart")],
        measure: round_gap(0.0, "Nested"),
        ..ROUNDS
    },
    Case {
        name: "tangent-contact-through-a-coincident-chain",
        points: &[(-4.0, 0.0, true), (0.0, 0.0, true), (1.0, 3.0, false),
                  (0.0, 0.0, false), (0.0, 0.0, false)],
        circles: &[(2, 3.0, false)],
        point_relations: &[("Coincident", 1, 3), ("Coincident", 3, 4)],
        attachments: &[(4, Circle(0))],
        radii: &[(Circle(0), 3.0)],
        pairs: &[("Tangent", Segment(0), Circle(0), 0.0, false, "Apart")],
        ..LINE
    },
    Case {
        name: "tangent-arcs-sharing-a-fixed-endpoint",
        points: &[(-3.0, 0.0, true), (0.0, 0.0, true), (-3.0, 3.0, true),
                  (2.0, 0.3, false), (2.0, -2.0, false)],
        circles: &[],
        arcs: &[(0, 1, 2), (3, 1, 4)],
        point_relations: &[("Vertical", 3, 4)],
        radii: &[(Arc(1), 2.0)],
        pairs: &[("Tangent", Arc(0), Arc(1), 0.0, false, "Apart")],
        measure: ("RoundDistance", Arc(0), Arc(1), 0.0, false, "Apart"),
        ..ROUNDS
    },
    Case {
        name: "slot-overall-length-drives-the-second-cap",
        points: &[(0.0, 0.0, true), (0.0, 2.0, true), (0.0, -2.0, true),
                  (8.0, 0.0, true), (8.0, -3.0, false), (8.0, 3.0, false)],
        circles: &[],
        arcs: &[(0, 1, 2), (3, 4, 5)],
        point_relations: &[("Vertical", 3, 4), ("Vertical", 3, 5)],
        pairs: &[("SlotOverallLength", Arc(0), Arc(1), 12.0, false, "Apart")],
        measure: ("SlotOverallLength", Arc(0), Arc(1), 0.0, false, "Apart"),
        ..ROUNDS
    },
    Case {
        name: "concentric-circle-and-arc-with-equal-radii",
        points: &[(1.0, 2.0, false), (0.0, 0.0, true), (3.0, 0.0, true), (0.0, 3.0, true)],
        circles: &[(0, 2.0, false)],
        arcs: &[(1, 2, 3)],
        pairs: &[
            ("Concentric", Circle(0), Arc(0), 0.0, false, "Apart"),
            ("EqualRadius", Arc(0), Circle(0), 0.0, false, "Apart"),
        ],
        measure: ("RoundDistance", Circle(0), Arc(0), 0.0, false, "Nested"),
        ..ROUNDS
    },
    Case {
        name: "contradictory-round-gaps-retain-input-pose",
        pairs: &[round_gap(2.0, "Apart"), round_gap(3.0, "Apart")],
        ..ROUNDS
    },
    Case {
        name: "opposite-arcs-lift-a-shared-center-in-curve-order",
        points: &[(0.0, 0.0, false), (10.0, 0.0, true), (-10.0, 0.0, true)],
        circles: &[],
        arcs: &[(0, 1, 2), (0, 2, 1)],
        radii: &[(Arc(1), 12.0), (Arc(0), 12.0)],
        measure: ("RoundDistance", Arc(0), Arc(1), 0.0, false, "Nested"),
        ..ROUNDS
    },
    Case {
        name: "nonparallel-chords-lift-their-common-center",
        points: &[(0.0, 0.0, false), (10.0, 0.0, true), (-10.0, 0.0, true),
                  (0.0, -8.0, false), (0.0, 8.0, false), (0.0, 20.0, true)],
        circles: &[],
        arcs: &[(0, 1, 2), (0, 2, 1), (0, 3, 4)],
        point_relations: &[("Vertical", 5, 3), ("Vertical", 5, 4)],
        radii: &[(Arc(0), 12.0), (Arc(1), 12.0), (Arc(2), 9.0)],
        measure: ("RoundDistance", Arc(0), Arc(2), 0.0, false, "Nested"),
        ..ROUNDS
    },
    Case {
        name: "line-gap-starts-with-the-circle-center-on-the-line",
        points: &[(-4.0, 0.0, true), (4.0, 0.0, true), (2.0, 0.0, false), (2.0, 1.0, true)],
        circles: &[(2, 3.0, false)],
        point_relations: &[("Vertical", 2, 3)],
        point_distances: &[(3, 2, 4.0)],
        radii: &[(Circle(0), 3.0)],
        pairs: &[line_gap(2.0, false, Circle(0))],
        ..LINE
    },
    Case {
        name: "line-tangency-starts-with-the-circle-center-on-the-line",
        points: &[(-4.0, 0.0, true), (4.0, 0.0, true), (2.0, 0.0, false), (2.0, 1.0, true)],
        circles: &[(2, 3.0, false)],
        point_relations: &[("Vertical", 2, 3)],
        point_distances: &[(3, 2, 2.0)],
        radii: &[(Circle(0), 3.0)],
        pairs: &[("Tangent", Segment(0), Circle(0), 0.0, false, "Apart")],
        ..LINE
    },
    Case {
        name: "separated-round-gap-starts-with-coincident-centers",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (1.0, 0.0, true)],
        circles: &[(0, 3.0, true), (1, 2.0, false)],
        point_relations: &[("Horizontal", 0, 1)],
        point_distances: &[(2, 1, 6.0)],
        radii: &[(Circle(1), 2.0)],
        pairs: &[round_gap(2.0, "Apart")],
        ..ROUNDS
    },
    Case {
        name: "crossing-gap-opens-toward-the-negative-axis",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (-1.0, 0.0, true)],
        circles: &[(0, 3.0, true), (1, 2.0, false)],
        point_relations: &[("Horizontal", 0, 1)],
        point_distances: &[(2, 1, 3.0)],
        radii: &[(Circle(1), 2.0)],
        pairs: &[round_gap(1.0, "Crossing")],
        measure: round_gap(0.0, "Crossing"),
        ..ROUNDS
    },
    Case {
        name: "two-dimensional-round-gap-with-third-anchor",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (8.0, 0.0, true), (0.0, 6.0, true)],
        circles: &[(0, 2.0, true), (1, 1.0, false)],
        radii: &[(Circle(1), 1.0)],
        pairs: &[round_gap(2.0, "Apart")],
        point_distances: &[(2, 1, 5.0), (3, 1, 5.0)],
        ..ROUNDS
    },
    Case {
        name: "two-dimensional-round-gap-from-stationary-anchor-residuals",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (10.0, 0.0, true), (0.0, 10.0, true)],
        circles: &[(0, 2.0, true), (1, 1.0, false)],
        radii: &[(Circle(1), 1.0)],
        pairs: &[round_gap(std::f64::consts::SQRT_2 * 10.0 - 3.0, "Apart")],
        point_distances: &[(2, 1, 10.0), (3, 1, 10.0)],
        ..ROUNDS
    },
    Case {
        name: "two-dimensional-round-gap-with-mirrored-anchors",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (8.0, 0.0, true)],
        circles: &[(0, 2.0, true), (1, 1.0, false)],
        radii: &[(Circle(1), 1.0)],
        pairs: &[round_gap(2.0, "Apart")],
        point_distances: &[(2, 1, 5.0)],
        ..ROUNDS
    },
    Case {
        name: "two-dimensional-round-gap-with-tangent-anchor",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (10.0, 0.0, true)],
        circles: &[(0, 2.0, true), (1, 1.0, false)],
        radii: &[(Circle(1), 1.0)],
        pairs: &[round_gap(2.0, "Apart")],
        point_distances: &[(2, 1, 5.0)],
        ..ROUNDS
    },
    Case {
        name: "two-dimensional-arc-gap-with-line-anchor",
        points: &[(0.0, 0.0, true), (2.0, 0.0, true), (0.0, 2.0, true),
                  (0.0, 0.0, false), (-6.0, 3.0, true), (6.0, 3.0, true), (9.0, 3.0, true)],
        circles: &[(3, 1.0, false)],
        arcs: &[(0, 1, 2)],
        segments: &[(4, 5)],
        attachments: &[(3, Segment(0))],
        radii: &[(Circle(0), 1.0)],
        pairs: &[("RoundDistance", Arc(0), Circle(0), 2.0, false, "Apart")],
        measure: ("RoundDistance", Arc(0), Circle(0), 0.0, false, "Apart"),
        point_distances: &[(6, 3, 5.0)],
        ..ROUNDS
    },
    Case {
        name: "two-dimensional-crossing-gap-from-stationary-anchor-residuals",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (10.0, 0.0, true), (0.0, 10.0, true)],
        circles: &[(0, 10.0, true), (1, 8.0, false)],
        radii: &[(Circle(1), 8.0)],
        pairs: &[round_gap(18.0 - std::f64::consts::SQRT_2 * 10.0, "Crossing")],
        measure: round_gap(0.0, "Crossing"),
        point_distances: &[(2, 1, 10.0), (3, 1, 10.0)],
        ..ROUNDS
    },
    Case {
        name: "two-dimensional-gap-drives-the-center-of-a-dimensioned-arc",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (10.0, 0.0, true), (0.0, 10.0, true)],
        circles: &[(0, 2.0, true)],
        arcs: &[(1, 2, 3)],
        radii: &[(Arc(0), 10.0)],
        pairs: &[("RoundDistance", Circle(0), Arc(0), std::f64::consts::SQRT_2 * 10.0 - 12.0, false, "Apart")],
        measure: ("RoundDistance", Circle(0), Arc(0), 0.0, false, "Apart"),
        point_distances: &[(2, 1, 10.0), (3, 1, 10.0)],
        ..ROUNDS
    },
    Case {
        name: "two-dimensional-gap-with-two-other-round-pair-anchors",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (10.0, 0.0, true), (0.0, 10.0, true)],
        circles: &[(0, 2.0, true), (1, 1.0, false), (2, 2.0, true), (3, 2.0, true)],
        radii: &[(Circle(1), 1.0)],
        pairs: &[
            round_gap(std::f64::consts::SQRT_2 * 10.0 - 3.0, "Apart"),
            ("RoundDistance", Circle(2), Circle(1), 7.0, false, "Apart"),
            ("RoundDistance", Circle(1), Circle(3), 7.0, false, "Apart"),
        ],
        ..ROUNDS
    },
    Case {
        name: "two-dimensional-gap-with-a-line-round-tangent-anchor",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (2.5, 6.0, true), (-6.0, -1.0, true), (6.0, -1.0, true)],
        segments: &[(3, 4)],
        circles: &[(0, 2.0, true), (1, 1.0, false)],
        radii: &[(Circle(1), 1.0)],
        point_distances: &[(2, 1, 6.5)],
        pairs: &[round_gap(2.0, "Apart"), ("Tangent", Segment(0), Circle(1), 0.0, false, "Apart")],
        ..ROUNDS
    },
    Case {
        name: "two-dimensional-gap-with-indirectly-placed-round-and-point-anchors",
        point_distances: &[(2, 1, 10.0), (3, 1, 10.0)],
        ..INDIRECT_ROUNDS
    },
    Case {
        name: "two-dimensional-gap-with-ambiguous-indirect-anchors",
        point_distances: &[(2, 1, 10.0)],
        ..INDIRECT_ROUNDS
    },
    Case {
        name: "nested-gap-opens-along-the-only-free-coordinate",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (0.0, 1.0, true)],
        circles: &[(0, 6.0, true), (1, 2.0, false)],
        point_relations: &[("Vertical", 0, 1)],
        point_distances: &[(2, 1, 2.0)],
        radii: &[(Circle(1), 2.0)],
        pairs: &[round_gap(1.0, "Nested")],
        measure: round_gap(0.0, "Nested"),
        ..ROUNDS
    },
    Case {
        name: "internal-tangency-opens-along-the-only-free-coordinate",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false), (0.0, 1.0, true)],
        circles: &[(0, 6.0, true), (1, 2.0, false)],
        point_relations: &[("Vertical", 0, 1)],
        point_distances: &[(2, 1, 3.0)],
        radii: &[(Circle(1), 2.0)],
        pairs: &[("Tangent", Circle(0), Circle(1), 0.0, false, "Apart")],
        measure: round_gap(0.0, "Nested"),
        ..ROUNDS
    },
    Case {
        name: "coincident-centers-with-no-side-to-choose",
        points: &[(0.0, 0.0, true), (0.0, 0.0, false)],
        circles: &[(0, 3.0, true), (1, 2.0, false)],
        point_relations: &[("Horizontal", 0, 1)],
        radii: &[(Circle(1), 2.0)],
        pairs: &[round_gap(1.0, "Apart")],
        ..ROUNDS
    },
];

fn pair_kind(pair: Pair, curve: &impl Fn(Curve) -> usize) -> ConstraintKind {
    let (kind, first, second, value, inside, mode) = pair;
    let (a, b) = (curve(first), curve(second));
    match kind {
        "LineRoundDistance" => {
            let (l, c) = if matches!(first, Segment(_)) { (a, b) } else { (b, a) };
            ConstraintKind::LineCircleDistance { l, c, value, inside }
        }
        "RoundDistance" => {
            let circles = match mode {
                "Apart" => TwoCircles::Apart,
                "Crossing" => TwoCircles::Crossing,
                "Nested" => TwoCircles::Nested,
                _ => panic!("unknown gap mode {mode}"),
            };
            ConstraintKind::CircleCircleDistance { a, b, value, circles }
        }
        "SlotOverallLength" => ConstraintKind::SlotOverallLength { a, b, value },
        "Tangent" => ConstraintKind::Tangent { a, b },
        "Concentric" => ConstraintKind::Concentric { a, b },
        "EqualRadius" => ConstraintKind::Equal { a, b },
        _ => panic!("unknown pair relation {kind}"),
    }
}

fn pair_json((kind, first, second, value, inside, mode): Pair) -> String {
    format!(
        r#"{{"kind":"{kind}","first":{},"second":{},"value":{value},"inside":{inside},"gapKind":"{mode}"}}"#,
        first.json(), second.json(),
    )
}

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
    let segments: Vec<_> = case.segments.iter().map(|&(a, b)| {
        let (a, b) = (points[a], points[b]);
        sketch.add_line_pts(a, b, None).expect("valid segment")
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
    let curve = |id| match id { Segment(i) => segments[i], Circle(i) => circles[i], Arc(i) => arcs[i] };

    for &(kind, first, second) in case.point_relations {
        let (p, q) = (points[first], points[second]);
        let relation = match kind {
            "Horizontal" => ConstraintKind::HorizontalPoints { p, q },
            "Vertical" => ConstraintKind::VerticalPoints { p, q },
            "Coincident" => ConstraintKind::Coincident { p, q },
            _ => panic!("unknown point relation {kind}"),
        };
        sketch.add_constraint(relation, None).expect("valid point relation");
    }
    for &(first, second, value) in case.point_distances {
        let (p, q) = (points[first], points[second]);
        sketch.add_constraint(ConstraintKind::Distance { p, q, value }, None).expect("valid point distance");
    }
    for &(point, binding) in case.attachments {
        sketch.add_constraint(ConstraintKind::PointOnCurve { p: points[point], c: curve(binding) }, None)
            .expect("valid attachment");
    }
    for &(binding, value) in case.radii {
        sketch.add_constraint(ConstraintKind::Radius { c: curve(binding), value }, None)
            .expect("valid radius dimension");
    }
    for &pair in case.pairs {
        sketch.add_constraint(pair_kind(pair, &curve), None).expect(case.name);
    }

    let report = solve(&mut sketch);
    let dof = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let point_inputs: Vec<_> = case.points.iter().map(|&(x, y, fixed)| {
        format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)
    }).collect();
    let segment_inputs: Vec<_> = case.segments.iter().map(|&(start, end)| {
        format!(r#"{{"start":{start},"end":{end}}}"#)
    }).collect();
    let circle_inputs: Vec<_> = case.circles.iter().map(|&(center, radius, fixed)| {
        format!(r#"{{"center":{center},"radius":{radius},"isFixed":{fixed}}}"#)
    }).collect();
    let arc_inputs: Vec<_> = case.arcs.iter().map(|&(center, start, end)| {
        format!(r#"{{"center":{center},"start":{start},"end":{end}}}"#)
    }).collect();
    let mut point_relations: Vec<_> = case.point_relations.iter().map(|&(kind, first, second)| {
        format!(r#"{{"kind":"{kind}","first":{first},"second":{second}}}"#)
    }).collect();
    for &(first, second, value) in case.point_distances {
        point_relations.push(format!(r#"{{"kind":"Distance","first":{first},"second":{second},"value":{value}}}"#));
    }
    let attachments: Vec<_> = case.attachments.iter().map(|&(point, curve)| {
        format!(r#"{{"kind":"OnCurve","point":{point},"curve":{}}}"#, curve.json())
    }).collect();
    let mut circle_dimensions = Vec::new();
    let mut arc_dimensions = Vec::new();
    for &(binding, value) in case.radii {
        match binding {
            Circle(first) => circle_dimensions.push(format!(r#"{{"kind":"Radius","first":{first},"value":{value}}}"#)),
            Arc(arc) => arc_dimensions.push(format!(r#"{{"kind":"Radius","arc":{arc},"value":{value}}}"#)),
            Segment(_) => panic!("a fixture radius needs a round curve"),
        }
    }
    let pairs: Vec<_> = case.pairs.iter().copied().map(pair_json).collect();
    let positions: Vec<_> = points.iter().map(|&id| {
        let point = sketch.point(id).expect("point survives solving");
        format!("[{},{}]", point.x, point.y)
    }).collect();
    let radii: Vec<_> = circles.iter().map(|&c| {
        measure_dimension(&sketch, &ConstraintKind::Radius { c, value: 0.0 }).expect("valid measured radius").to_string()
    }).collect();
    let measurement = measure_dimension(&sketch, &pair_kind(case.measure, &curve)).expect("valid measured pair");
    format!(
        concat!(
            r#"{{"name":"{}","points":[{}],"segments":[{}],"circles":[{}],"arcs":[{}],"#,
            r#""pointRelations":[{}],"attachments":[{}],"circleDimensions":[{}],"arcDimensions":[{}],"pairs":[{}],"#,
            r#""degreesOfFreedom":{},"positions":[{}],"radii":[{}],"measure":{},"measurement":{}}}"#,
        ),
        case.name, point_inputs.join(","), segment_inputs.join(","), circle_inputs.join(","), arc_inputs.join(","),
        point_relations.join(","), attachments.join(","), circle_dimensions.join(","), arc_dimensions.join(","), pairs.join(","), dof,
        positions.join(","), radii.join(","), pair_json(case.measure), measurement,
    )
}

fn main() {
    let cases: Vec<_> = CASES.iter().map(capture).collect();
    println!("[{}]", cases.join(","));
}
