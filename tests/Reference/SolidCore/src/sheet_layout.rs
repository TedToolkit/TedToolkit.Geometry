use std::f64::consts::{FRAC_PI_2, FRAC_PI_6, PI, TAU};

use solidcore_ops::develop::{JointRefusal, LapOps, Refusal, Rigid2Ops, develop, fold};
use solidcore_record::{Loop2, Region2, Seg2, Vec2, Vec3, develop::{
    Anchor, Bend, Corner, CornerRelief, Cut, Datum, EdgeFrom, Joint, JointKind, Lap, Panel, Relief, Rigid2, Rigid3, Rip, Sheet, Surface, Tail, ZoneEnds,
}};

pub(super) fn run() {
    let mut roll = sheet(vec![
        panel("floor", 100., 40.),
        Panel { surface: Surface::Cylinder { radius: 30., material_inward: true }, ..panel("roll", 100., FRAC_PI_2) },
        panel("wall", 100., 30.),
        panel("loose", 12., 6.),
        Panel { name: "empty".into(), ..Panel::default() },
    ], vec![seam(0, 40., 1, 0., 100.), seam(1, FRAC_PI_2, 2, 0., 100.)]);
    roll.cuts.push(Cut { panel: 3, region: rectangle(1., 2., 2., 3.) });
    capture("roll", &roll, &[(0, pose(0.3, 4., -7.)), (2, pose(1., 1000., 40.))]);

    let mut sharp = sheet(vec![panel("base", 20., 12.), panel("flange", 20., 8.)], vec![seam(0, 12., 1, 0., 20.)]);
    sharp.joints[0].kind = JointKind::Bend(bend(Datum::Sharp));
    capture("sharp", &sharp, &[(0, Rigid2::IDENTITY)]);
    let mut hem = sharp.clone();
    hem.joints[0].kind = JointKind::Bend(bend(Datum::Tangent));
    capture("hem", &hem, &[(1, pose(-0.4, -3., 8.))]);

    let ring = sheet(vec![panel("a", 10., 5.), panel("b", 10., 5.), panel("c", 10., 5.)],
        vec![seam(0, 5., 1, 0., 10.), seam(1, 5., 2, 0., 10.), seam(2, 5., 0, 0., 10.)]);
    capture("ring", &ring, &[(0, Rigid2::IDENTITY)]);

    let cone = sheet(vec![Panel { name: "cone".into(),
        surface: Surface::Cone { half_angle: FRAC_PI_6, material_inward: false },
        region: rectangle(100., TAU + 0.2, 10., 0.9),
    }], vec![]);
    capture_fold("cone", &cone, &[(0, Rigid2::IDENTITY)]);
    let flat = develop(&roll, &[(0, Rigid2::IDENTITY)]).unwrap();
    super::row("sheet-fold-roots", [flat.pieces.len() as f64,
        f64::from(matches!(fold(&roll, &flat, &[]), Err(Refusal::Roots(count)) if count == flat.pieces.len())),
    ]);

    let mut invalid = sharp;
    let JointKind::Bend(geometry) = &mut invalid.joints[0].kind else { unreachable!() };
    geometry.angle = PI;
    let sharp_bad = matches!(develop(&invalid, &[]), Err(Refusal::Joint { joint: 0, why: JointRefusal::HalfTurnSharp }));
    invalid.joints[0].a.dir = Vec2::new(2., 0.);
    let axis_bad = matches!(develop(&invalid, &[]), Err(Refusal::Joint { joint: 0, why: JointRefusal::NotUnit }));
    let no_panel = matches!(develop(&invalid, &[(50, Rigid2::IDENTITY)]), Err(Refusal::NoPanel(50)));
    super::row("sheet-layout-refusals", [f64::from(sharp_bad), f64::from(axis_bad), f64::from(no_panel)]);
    rigid();
    capture_reliefs();
    capture_lap();
    capture_rips();
}

fn sheet(panels: Vec<Panel>, joints: Vec<Joint>) -> Sheet {
    Sheet { thickness: 2., k_factor: 0.3, panels, joints, ..Sheet::default() }
}

fn panel(name: &str, width: f64, height: f64) -> Panel {
    Panel { name: name.into(), region: rectangle(0., 0., width, height), ..Panel::default() }
}

fn seam(a: usize, ya: f64, b: usize, yb: f64, x: f64) -> Joint {
    let anchor = |panel, y| Anchor { panel, origin: Vec2::new(x, y), dir: Vec2::new(-1., 0.) };
    Joint { a: anchor(a, ya), b: anchor(b, yb), kind: JointKind::Seam }
}

fn bend(datum: Datum) -> Bend {
    Bend { angle: if datum == Datum::Sharp { FRAC_PI_2 } else { PI }, radius: 4.,
        toward_material: datum == Datum::Sharp, datum, length: 20.,
        ends: ZoneEnds { near: (2., 17.), far: (1., 15.) },
        tails: (Tail::Trim, Tail::Keep), relief: (Relief::None, Relief::None) }
}

fn rectangle(x: f64, y: f64, w: f64, h: f64) -> Region2 {
    let points = [Vec2::new(x, y), Vec2::new(x + w, y), Vec2::new(x + w, y + h), Vec2::new(x, y + h)];
    Region2 { outer: Loop2 { segs: (0..4).map(|i| Seg2::Line { a: points[i], b: points[(i + 1) % 4] }).collect() }, holes: vec![] }
}

fn pose(angle: f64, x: f64, y: f64) -> Rigid2 {
    Rigid2 { shift: Vec2::new(x, y), ..Rigid2::turn(angle) }
}

fn capture(name: &str, sheet: &Sheet, anchors: &[(usize, Rigid2)]) {
    let dev = develop(sheet, anchors).unwrap();
    let mut row = vec![dev.placements.len() as f64];
    for (p, panel) in dev.placements.iter().zip(&dev.panels) {
        let p = p.unwrap();
        row.extend([p.cos, p.sin, p.shift.x, p.shift.y, f64::from(panel.is_some())]);
        if let Some(panel) = panel {
            row.push(area(&panel.region));
            let origin = solidcore_convert::seg2(&panel.region.outer.segs[0]).point_at(0.);
            row.extend([origin.x, origin.y]);
        }
    }
    row.push(dev.pieces.len() as f64);
    for piece in &dev.pieces {
        row.push(piece.len() as f64);
        row.extend(piece.iter().map(|i| *i as f64));
    }
    row.push(dev.loops.len() as f64);
    for m in &dev.loops {
        row.extend([m.joint as f64, m.distance, m.angle]);
    }
    row.push(dev.zones.len() as f64);
    for zone in &dev.zones {
        row.extend([zone.joint as f64, zone.panels[0] as f64, zone.panels[1] as f64, area(&zone.region)]);
        for p in zone.near.into_iter().chain(zone.far) { row.extend([p.x, p.y]); }
    }
    row.push(dev.trims.len() as f64);
    for trim in &dev.trims {
        row.extend([trim.panel as f64, trim.joint as f64, area(&trim.region)]);
        for p in trim.line { row.extend([p.x, p.y]); }
    }
    row.push(dev.cuts.len() as f64);
    for cut in &dev.cuts {
        let origin = solidcore_convert::seg2(&cut.outer.segs[0]).point_at(0.);
        row.extend([area(cut), origin.x, origin.y]);
    }
    super::row(&format!("sheet-layout-{name}"), row);
    capture_fold(name, sheet, anchors);
}

fn area(region: &Region2) -> f64 {
    solidcore_convert::loop2(&region.outer).signed_area().unwrap().value
}

fn capture_reliefs() {
    let root = [(0, Rigid2::IDENTITY)];
    for (name, span, relief) in [
        ("keep", (5., 95.), (Relief::None, Relief::None)),
        ("notch", (5., 95.), (Relief::Notch, Relief::None)),
        ("slot", (20., 80.), (Relief::Slot { width: 30., depth: 1. }, Relief::Slot { width: 2., depth: 1. })),
        ("unrelieved", (20., 80.), (Relief::None, Relief::Slot { width: 0., depth: 1. })),
    ] {
        let flat = develop(&relief_bracket(relief_bend(span, relief)), &root).unwrap();
        let mut row = vec![flat.trims.len() as f64];
        for trim in &flat.trims {
            row.extend([trim.panel as f64, trim.joint as f64]);
            for p in trim.line { row.extend([p.x, p.y]); }
            append_relief_region(&mut row, &trim.region);
        }
        row.push(flat.unrelieved.len() as f64);
        for &(joint, panel, along) in &flat.unrelieved { row.extend([joint as f64, panel as f64, along]); }
        super::row(&format!("sheet-relief-{name}"), row);
    }
    for (name, kind, flip) in [
        ("round", CornerRelief::Round, false),
        ("round-flipped", CornerRelief::Round, true),
        ("square", CornerRelief::Square, false),
        ("square-flipped", CornerRelief::Square, true),
    ] {
        let flat = develop(&relief_corner(kind, flip), &root).unwrap();
        let mut row = vec![flat.cuts.len() as f64];
        for cut in &flat.cuts { append_relief_region(&mut row, cut); }
        super::row(&format!("sheet-relief-{name}"), row);
    }

    let mut torn = relief_corner(CornerRelief::Round, false);
    torn.corners.clear();
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let JointKind::Bend(bend) = &mut torn.joints[0].kind else { unreachable!() };
    bend.relief.1 = Relief::Tear { normal: Vec3::new(-s, 0., s), offset: -100. * s };
    bend.ends.far.1 = 98. - 0.5 * s;
    let flat = develop(&torn, &root).unwrap();
    let zone = flat.zones.iter().find(|zone| zone.joint == 0).unwrap();
    let mut row = Vec::new();
    append_relief_region(&mut row, &zone.region);
    super::row("sheet-relief-tear", row);

    super::row("sheet-relief-refusal", [0., f64::NAN].map(|offset| {
        let bracket = relief_bracket(relief_bend((0., 100.), (Relief::None, Relief::Tear {
            normal: Vec3::new(1e-6, 0., 1.), offset,
        })));
        f64::from(matches!(develop(&bracket, &root), Err(Refusal::Joint { joint: 0, why: JointRefusal::TornEnd })))
    }));
}

fn relief_bend(span: (f64, f64), relief: (Relief, Relief)) -> Bend {
    Bend { angle: FRAC_PI_2, radius: 2., toward_material: true, datum: Datum::Sharp,
        length: span.1, ends: ZoneEnds { near: span, far: span }, tails: (Tail::Keep, Tail::Trim), relief }
}

fn relief_anchor(panel: usize, x: f64, y: f64, dx: f64, dy: f64) -> Anchor {
    Anchor { panel, origin: Vec2::new(x, y), dir: Vec2::new(dx, dy) }
}

fn relief_bracket(bend: Bend) -> Sheet {
    let chart = pose(1.1, 7., -3.);
    Sheet { k_factor: 0.5, ..sheet(vec![panel("base", 100., 60.),
        Panel { name: "flange".into(), region: chart.region(&rectangle(0., -20., 100., 20.)), ..Panel::default() }],
        vec![Joint { a: relief_anchor(0, 0., 0., 1., 0.), b: relief_anchor(1, 7., -3., chart.cos, chart.sin),
            kind: JointKind::Bend(bend) }]) }
}

fn relief_corner(kind: CornerRelief, flip: bool) -> Sheet {
    let north = Joint { a: relief_anchor(0, 0., 0., 1., 0.), b: relief_anchor(1, 0., 0., 1., 0.),
        kind: JointKind::Bend(relief_bend((0., 96.), (Relief::None, Relief::Notch))) };
    let east = if flip {
        Joint { a: relief_anchor(2, 60., 0., -1., 0.), b: relief_anchor(0, 100., 60., 0., -1.),
            kind: JointKind::Bend(relief_bend((0., 56.), (Relief::None, Relief::Notch))) }
    } else {
        Joint { a: relief_anchor(0, 100., 0., 0., 1.), b: relief_anchor(2, 0., 0., 1., 0.),
            kind: JointKind::Bend(relief_bend((4., 60.), (Relief::Notch, Relief::None))) }
    };
    Sheet { k_factor: 0.5, corners: vec![Corner { joints: [0, 1], relief: kind, size: 8. }],
        ..sheet(vec![panel("floor", 100., 60.),
            Panel { name: "wall a".into(), region: rectangle(0., -30., 100., 30.), ..Panel::default() },
            Panel { name: "wall b".into(), region: rectangle(0., -30., 60., 30.), ..Panel::default() }], vec![north, east]) }
}

fn append_relief_region(row: &mut Vec<f64>, region: &Region2) {
    row.extend([area(region), region.outer.segs.len() as f64]);
    for segment in &region.outer.segs {
        row.push(match segment { Seg2::Line { .. } => 0., Seg2::Arc { .. } => 1., Seg2::Cubic { .. } => 2.,
            _ => unreachable!() });
        let segment = solidcore_convert::seg2(segment);
        for t in [0., 0.5, 1.] {
            let p = segment.point_at(t);
            row.extend([p.x, p.y]);
        }
    }
}

fn capture_lap() {
    let miter = Lap::Miter { gap: 0.5 };
    let cases = [
        (miter, FRAC_PI_2, 2.), (miter, -FRAC_PI_2, 2.), (miter, 0., 2.),
        (miter, PI, 2.), (miter, -PI, 2.), (miter, FRAC_PI_6, 1.5),
        (miter, 1e-12, 2.), (Lap::Miter { gap: 0. }, FRAC_PI_2, 2.),
        (Lap::Cut(0.4, 1.2), FRAC_PI_2, 2.), (Lap::Cut(-1., 2.), -FRAC_PI_6, 1.),
    ];
    super::row("sheet-rip-lap", cases.into_iter().flat_map(|(lap, angle, thickness)| {
        let (first, second) = lap.cuts(angle, thickness);
        [first, second]
    }));
}

fn capture_rips() {
    let mut bracket = relief_bracket(relief_bend((0., 100.), (Relief::None, Relief::None)));
    set_linear_rip(&mut bracket.joints[0], 100., FRAC_PI_2, Lap::Cut(0.5, 0.25));
    capture_rip("straight", &bracket);
    for (name, x) in [("notch-middle", 40.), ("notch-side", 10.)] {
        let mut shape = bracket.clone();
        shape.panels[0].region = polygon(&[(0., 0.), (x, 0.), (x, 10.), (x + 20., 10.),
            (x + 20., 0.), (100., 0.), (100., 60.), (0., 60.)]);
        capture_rip(name, &shape);
    }

    let r = 27.5;
    let arc = Seg2::Arc { center: Vec2::new(0., 23.), radius: r, start: 0., sweep: PI };
    let arc_trace = solidcore_convert::seg2(&arc);
    let mut plate = polygon(&[(-r, 23.), (-r, -23.), (r, -23.), (r, 23.)]);
    plate.outer.segs[3] = arc;
    for (name, exact) in [("arc-sampled", false), ("arc-exact", true)] {
        let edge = (0..33).map(|k| {
            let p = arc_trace.point_at(k as f64 / 32.);
            Vec2::new(p.x, p.y)
        }).collect();
        let roll_edge = (0..33).map(|k| Vec2::new(0., PI * k as f64 / 32.)).collect();
        let kind = JointKind::Rip(Rip { edges: (edge, roll_edge),
            curves: (if exact { vec![arc] } else { vec![] }, vec![]),
            turns: vec![-FRAC_PI_2; 33], lap: Lap::Cut(3., 0.) });
        let shape = sheet(vec![Panel { name: "plate".into(), region: plate.clone(), ..Panel::default() },
            roll_panel(r, 36., PI)], vec![Joint { a: relief_anchor(0, r, 23., -1., 0.),
                b: relief_anchor(1, 0., 0., 0., 1.), kind }]);
        capture_rip(name, &shape);
    }

    let mut joint = seam(0, FRAC_PI_2, 1, 0., 100.);
    set_linear_rip(&mut joint, 100., 0., Lap::Cut(2., 0.));
    capture_rip("roll", &sheet(vec![roll_panel(30., 100., FRAC_PI_2), panel("wall", 100., 30.)], vec![joint]));
    let mut tube = Joint { a: relief_anchor(0, 0., 0., 1., 0.), b: relief_anchor(0, 0., TAU, 1., 0.), kind: JointKind::Seam };
    set_linear_rip(&mut tube, 100., 0., Lap::Cut(0.6, 0.9));
    capture_rip("self-tube", &sheet(vec![roll_panel(30., 100., TAU)], vec![tube]));

    let alpha = FRAC_PI_6;
    let cone = Panel { name: "cone".into(), surface: Surface::Cone { half_angle: alpha, material_inward: false },
        region: rectangle(40., 0.2, 50., 0.7) };
    let kind = JointKind::Rip(Rip {
        edges: ((0..17).map(|i| Vec2::new(40. + 50. * i as f64 / 16., 0.2)).collect(),
                (0..17).map(|i| Vec2::new(50. * i as f64 / 16., 0.)).collect()),
        curves: (vec![], vec![]), turns: vec![0.; 17], lap: Lap::Cut(5., 0.),
    });
    let cone_joint = Joint { a: relief_anchor(0, 40., 0.2, 1., 0.), b: relief_anchor(1, 0., 0., 1., 0.), kind };
    capture_rip("cone", &sheet(vec![cone, panel("unused", 50., 30.)], vec![cone_joint]));

    let mut varied = bracket.clone();
    let joint = &mut varied.joints[0];
    let JointKind::Rip(rip) = &mut joint.kind else { unreachable!() };
    let at = |panel: Anchor| (0..5).map(|i| panel.origin + panel.dir * (25. * i as f64)).collect();
    rip.edges = (at(joint.a), at(joint.b));
    rip.turns = vec![0., FRAC_PI_6, FRAC_PI_2, FRAC_PI_6, 0.];
    rip.lap = Lap::Miter { gap: 0.2 };
    capture_rip("varying", &varied);

    let failures = [JointRefusal::RipPoints, JointRefusal::RipNotFinite, JointRefusal::RipLap,
        JointRefusal::RipOffSurface, JointRefusal::RipOffOutline, JointRefusal::RipAgainstOutline];
    super::row("sheet-rip-refusals", failures.into_iter().enumerate().map(|(i, why)| {
        let mut shape = bracket.clone();
        let JointKind::Rip(rip) = &mut shape.joints[0].kind else { unreachable!() };
        match i {
            0 => { rip.turns.pop(); }
            1 => rip.curves.0 = vec![Seg2::Cubic { p0: Vec2::ZERO, p1: Vec2::new(f64::NAN, 0.),
                p2: Vec2::new(70., 0.), p3: Vec2::new(100., 0.) }],
            2 => rip.lap = Lap::Cut(-1., 0.25),
            3 => rip.edges.0[1] = rip.edges.0[0],
            4 => rip.edges.0 = vec![Vec2::new(0., 5.), Vec2::new(100., 5.)],
            _ => rip.edges.0.reverse(),
        }
        let dev = develop(&shape, &[(0, Rigid2::IDENTITY)]);
        f64::from(matches!(dev, Err(Refusal::Joint { joint: 0, why: got }) if got == why))
    }));
}

fn roll_panel(radius: f64, length: f64, angle: f64) -> Panel {
    Panel { surface: Surface::Cylinder { radius, material_inward: true }, ..panel("roll", length, angle) }
}

fn polygon(points: &[(f64, f64)]) -> Region2 {
    let point = |i: usize| Vec2::new(points[i].0, points[i].1);
    Region2 { outer: Loop2 { segs: (0..points.len()).map(|i| Seg2::Line {
        a: point(i), b: point((i + 1) % points.len()),
    }).collect() }, holes: vec![] }
}

fn set_linear_rip(joint: &mut Joint, length: f64, turn: f64, lap: Lap) {
    let line = |a: Anchor| vec![a.origin, a.origin + a.dir * length];
    joint.kind = JointKind::Rip(Rip { edges: (line(joint.a), line(joint.b)),
        curves: (vec![], vec![]), turns: vec![turn, turn], lap });
}

fn capture_rip(name: &str, sheet: &Sheet) {
    let flat = develop(sheet, &[(0, Rigid2::IDENTITY)]).unwrap_or_else(|error| panic!("{name}: {error}"));
    let roots: Vec<Rigid3> = (0..flat.pieces.len()).map(|i| Rigid3 {
        shift: Vec3::new(10. * i as f64, 2. * i as f64, 3. * i as f64), ..Rigid3::IDENTITY
    }).collect();
    let folded = fold(sheet, &flat, &roots).unwrap();
    let mut row = vec![flat.pieces.len() as f64, flat.zones.len() as f64, flat.trims.len() as f64,
        flat.loops.len() as f64, folded.loops.len() as f64, folded.bends.iter().flatten().count() as f64];
    for piece in &flat.pieces {
        row.push(piece.len() as f64);
        row.extend(piece.iter().map(|i| *i as f64));
    }
    for (i, panel) in flat.panels.iter().enumerate() {
        let pose = flat.placements[i].unwrap();
        let spatial = folded.places[i].unwrap();
        row.extend([pose.shift.x, pose.shift.y, spatial.shift.x, spatial.shift.y, spatial.shift.z]);
        let panel = panel.as_ref().unwrap();
        append_relief_region(&mut row, &panel.region);
        for origin in &panel.origins[0] {
            row.extend(match *origin { EdgeFrom::Own(index) => [index as f64, -1.], EdgeFrom::Rip(index) => [-1., index as f64] });
        }
    }
    super::row(&format!("sheet-rip-{name}"), row);
}

fn rigid() {
    let from = Vec2::new(3., -1.);
    let to = Vec2::new(12., 8.);
    let motion = Rigid2::onto(from, Vec2::new(1., 2.), to, Vec2::new(-3., 1.)).unwrap();
    let composed = motion.then(&pose(-0.7, 2., -4.));
    let test = Vec2::new(-1., 7.);
    let moved = composed.point(test);
    let recovered = composed.inverse().point(moved);
    let arc = Seg2::Arc { center: Vec2::new(2., -1.), radius: 3., start: 0.7, sweep: -1.8 };
    let Seg2::Arc { center, radius, start, sweep } = composed.seg(&arc) else { unreachable!() };
    super::row("sheet-layout-rigid", [
        motion.cos, motion.sin, motion.shift.x, motion.shift.y, composed.angle(), moved.x, moved.y,
        recovered.x, recovered.y, center.x, center.y, radius, start, sweep,
        f64::from(Rigid2::onto(from, Vec2::new(1e-10, 0.), to, Vec2::new(1., 0.)).is_none()),
    ]);
}

fn capture_fold(name: &str, sheet: &Sheet, anchors: &[(usize, Rigid2)]) {
    let flat = develop(sheet, anchors).unwrap();
    let roots: Vec<Rigid3> = (0..flat.pieces.len()).map(|i| {
        let i = i as f64;
        let (sin, cos) = (0.2 + 0.1 * i).sin_cos();
        Rigid3 { x: Vec3::new(cos, sin, 0.), y: Vec3::new(-sin, cos, 0.), z: Vec3::Z,
            shift: Vec3::new(1. + 20. * i, 1. - 3. * i, 2. + 5. * i) }
    }).collect();
    let folded = fold(sheet, &flat, &roots).unwrap();
    let mut row = vec![folded.places.len() as f64];
    let append3 = |row: &mut Vec<f64>, p: Vec3| row.extend([p.x, p.y, p.z]);
    let append2 = |row: &mut Vec<f64>, p: Vec2| row.extend([p.x, p.y]);
    for (i, place) in folded.places.iter().enumerate() {
        let place = place.unwrap();
        for p in [place.shift, place.x, place.y, place.z] { append3(&mut row, p); }
        let (q, authored) = match sheet.panels[i].surface {
            Surface::Plane => (Vec2::new(2., 0.5), Vec2::new(2., 0.5)),
            Surface::Cylinder { .. } => (Vec2::new(35., 0.55), Vec2::new(35., 0.55)),
            Surface::Cone { .. } => (Vec2::new(104., 0.6), Vec2::new(104., TAU + 0.6)),
        };
        let p = folded.flat_point(i, q).unwrap();
        append2(&mut row, p);
        append2(&mut row, folded.param(i, p).unwrap());
        append3(&mut row, folded.panel_point(i, p, 0.73).unwrap());
        append3(&mut row, folded.surface_point(i, authored, 0.73).unwrap());
        row.push(f64::from(folded.axis(i).is_some()));
        if let Some((p, d)) = folded.axis(i) {
            append3(&mut row, p);
            append3(&mut row, d);
        }
    }
    row.push(folded.bends.len() as f64);
    for (i, bend) in folded.bends.iter().enumerate() {
        row.push(f64::from(bend.is_some()));
        if let Some(bend) = bend {
            row.push(bend.angle());
            append2(&mut row, bend.flat_way());
            let (p, d) = bend.axis();
            append3(&mut row, p);
            append3(&mut row, d);
            let point = bend.at(7.5, 0.37 * bend.angle(), 0.8);
            append3(&mut row, point);
            let (back, depth, normal) = bend.unwrapped(point).unwrap();
            append2(&mut row, back);
            row.push(depth);
            append3(&mut row, normal);
            let (long, angle) = bend.wrapped(back);
            row.extend([long, angle]);
            let zone = flat.zones.iter().find(|zone| zone.joint == i).unwrap();
            for q in [zone.near[0], zone.far[0]] {
                append3(&mut row, bend.point(q, 0.8));
            }
        }
    }
    row.push(folded.loops.len() as f64);
    for m in folded.loops {
        row.extend([m.joint as f64, m.distance, m.angle]);
    }
    super::row(&format!("sheet-fold-{name}"), row);
}
