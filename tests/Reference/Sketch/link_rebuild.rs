use solidcraft_sketch::{ConstraintKind as Kind, CurveKind, LinkGeom, LinkKind, LinkSource, OffsetChain, Sketch, solve};

macro_rules! at {
    ($sketch:expr, $x:expr, $y:expr) => {{
        let mut point = $sketch.point(0).unwrap();
        (point.x, point.y) = ($x, $y);
        point
    }};
}

fn observe(name: &str, dropped: usize, kept: &[bool], points: &[(f64, f64)], radii: &[f64]) -> String {
    let array = |values: Vec<String>| format!("[{}]", values.join(","));
    let kept = array(kept.iter().map(ToString::to_string).collect());
    let points = array(points.iter().map(|(x,y)| format!("[{x},{y}]")).collect());
    let radii = array(radii.iter().map(ToString::to_string).collect());
    format!(r#"{{"name":"{name}","dropped":{dropped},"kept":{kept},"points":{points},"radii":{radii}}}"#)
}

fn trim_corners() -> String {
    let mut sketch = Sketch::new();
    let square = [(-10., -10.), (10., -10.), (10., 10.), (-10., 10.)];
    let chamfer = [(-8., -10.), (8., -10.), (10., -8.), (10., 8.), (8., 10.), (-8., 10.), (-10., 8.), (-10., -8.)];
    let layout = |xy: &[(f64, f64)]| (0..xy.len()).map(|i| {
        let ((x, y), (u, v)) = (xy[i], xy[(i + 1) % xy.len()]);
        LinkGeom::Line(at!(sketch, x, y), at!(sketch, u, v))
    }).collect::<Vec<_>>();
    let (before, after) = (layout(&square), layout(&chamfer));
    let link = sketch.add_link(LinkKind::Project, LinkSource::Face { body: "Block".into(), at: Default::default() }, &before).unwrap();
    let top = sketch.link_curves(&link)[2];
    let top_id = sketch.curves[top].id.clone();
    let corner = sketch.link_points(&link).into_iter().find(|&point| sketch.point(point) == Some(at!(sketch, 10., -10.))).unwrap();
    let on_edge = sketch.add_point(at!(sketch, 3., 10.), None).unwrap();
    let at_corner = sketch.add_point(at!(sketch, 10., -10.), None).unwrap();
    let incidence = sketch.add_constraint(Kind::PointOnCurve { p: on_edge, c: top }, None).unwrap();
    let coincidence = sketch.add_constraint(Kind::Coincident { p: at_corner, q: corner }, None).unwrap();
    let length = sketch.add_constraint(Kind::Length { l: top, value: 20. }, None).unwrap();
    let update = sketch.update_link_detail(&link, &after).unwrap();
    assert!(update.rebuilt);
    assert!(solve(&mut sketch).ok());
    let top = sketch.curve_index(&top_id).unwrap();
    let (a, b) = sketch.curves[top].kind.ends().unwrap();
    let kept = [incidence, coincidence, length].map(|id| sketch.constraints.iter().any(|constraint| constraint.id == id));
    observe("trimmed-edge-keeps-incidence-and-loses-extent", update.dropped.len(), &kept,
        &[a, b].map(|index| { let at = sketch.point(index).unwrap(); (at.x, at.y) }), &[])
}

fn named_edge() -> String {
    let mut sketch = Sketch::new();
    let old = [LinkGeom::Spline {
        pts: vec![at!(sketch, 0., 1.), at!(sketch, 1., 1.), at!(sketch, 1., 0.)],
        control: true, degree: 2, periodic: false,
        nurbs: Some(solidcraft_sketch::Nurbs { knots: vec![0.,0.,0.,1.,1.,1.],
            weights: vec![1.,std::f64::consts::FRAC_1_SQRT_2,1.] }),
    }];
    let link = sketch.add_link(LinkKind::Project, LinkSource::Edge { body: "Rim".into(), at: Default::default() }, &old).unwrap();
    sketch.links[0].edge_name = Some("rim".into());
    let curve = sketch.link_curves(&link)[0];
    let old_id = sketch.curves[curve].id.clone();
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let p = sketch.add_point(at!(sketch, half, half), None).unwrap();
    let attached = sketch.add_constraint(Kind::PointOnCurve { p, c: curve }, None).unwrap();
    let fresh = [LinkGeom::Arc { c: at!(sketch, 0., 0.), a: at!(sketch, 1., 0.), b: at!(sketch, 0., 1.) }];
    let update = sketch.update_link_named_detail(&link, &fresh, &["rim".into()]).unwrap();
    let curve = sketch.curve_index(&old_id).unwrap();
    assert!(matches!(sketch.curves[curve].kind, CurveKind::Arc { .. }));
    assert!(solve(&mut sketch).ok());
    let kept = sketch.constraints.iter().any(|constraint| constraint.id == attached);
    observe("named-spline-becomes-the-same-reversed-arc", update.dropped.len(), &[kept], &[], &[])
}

fn rings(tie: bool) -> String {
    let mut sketch = Sketch::new();
    let center = sketch.point(0).unwrap();
    let before = [LinkGeom::Circle(center, 10.), LinkGeom::Circle(center, 8.)];
    let link = sketch.add_link(LinkKind::Intersect, LinkSource::Body { body: "Pipe".into() }, &before).unwrap();
    let circles = sketch.link_curves(&link);
    let keys: Vec<_> = circles.iter().map(|&index| sketch.curves[index].id.clone()).collect();
    for (&c, radius) in circles.iter().zip([10., 8.]) {
        let point = sketch.add_point(at!(sketch, radius, 0.), None).unwrap();
        sketch.add_constraint(Kind::PointOnCurve { p: point, c }, None).unwrap();
    }
    let mut fresh = vec![LinkGeom::Circle(center, if tie { 9. } else { 8. })];
    if !tie { fresh.push(LinkGeom::Circle(center, 6.)); }
    fresh.push(LinkGeom::Point(at!(sketch, 42., 0.)));
    let update = sketch.update_link_detail(&link, &fresh).unwrap();
    let kept: Vec<_> = keys.iter().map(|id| sketch.curve_index(id).is_some()).collect();
    let radii: Vec<_> = keys.iter().filter_map(|id| {
        let index = sketch.curve_index(id)?;
        match sketch.curves[index].kind { CurveKind::Circle { r, .. } => Some(r), _ => None }
    }).collect();
    observe(if tie { "ambiguous-concentric-circle-is-unclaimed" } else { "concentric-circles-follow-radius-rank" },
        update.dropped.len(), &kept, &[], &radii)
}

fn saved_halves() -> String {
    let mut sketch = Sketch::new();
    let (c, e, w) = (at!(sketch, 0., 0.), at!(sketch, 5., 0.), at!(sketch, -5., 0.));
    let old = [LinkGeom::Arc { c, a: e, b: w }, LinkGeom::Arc { c, a: w, b: e }];
    let link = sketch.add_link(LinkKind::Project, LinkSource::Edge { body: "Round".into(), at: Default::default() }, &old).unwrap();
    let ids: Vec<_> = sketch.link_curves(&link).iter().map(|&index| sketch.curves[index].id.clone()).collect();
    let update = sketch.update_link_detail(&link, &[LinkGeom::Circle(c, 7.)]).unwrap();
    let kept: Vec<_> = ids.iter().map(|id| sketch.curve_index(id).is_some()).collect();
    let radii: Vec<_> = ids.iter().map(|id| {
        let index = sketch.curve_index(id).unwrap();
        let CurveKind::Arc { c, a, .. } = sketch.curves[index].kind else { panic!() };
        let (c, a) = (sketch.point(c).unwrap(), sketch.point(a).unwrap());
        (c.x - a.x).hypot(c.y - a.y)
    }).collect();
    observe("saved-halves-survive-a-whole-circle-projection", update.dropped.len(), &kept, &[], &radii)
}

fn saved_arc() -> String {
    let mut sketch = Sketch::new();
    let (c, a, b) = (at!(sketch, 0., 0.), at!(sketch, 1., 0.), at!(sketch, 0., 1.));
    let link = sketch.add_link(LinkKind::Project, LinkSource::Edge { body: "Rim".into(), at: Default::default() },
        &[LinkGeom::Arc { c, a, b }]).unwrap();
    let arc = sketch.link_curves(&link)[0];
    let id = sketch.curves[arc].id.clone();
    sketch.add_constraint(Kind::Radius { c: arc, value: 1. }, None).unwrap();
    let fresh = [LinkGeom::Spline { pts: vec![b, at!(sketch, 1., 1.), a], control: true, degree: 2, periodic: false,
        nurbs: Some(solidcraft_sketch::Nurbs { knots: vec![0.,0.,0.,1.,1.,1.],
            weights: vec![1.,std::f64::consts::FRAC_1_SQRT_2,1.] }) }];
    let update = sketch.update_link_detail(&link, &fresh).unwrap();
    let arc = sketch.curve_index(&id).unwrap();
    let CurveKind::Arc { c, a, b } = sketch.curves[arc].kind else { panic!() };
    let (c, a) = (sketch.point(c).unwrap(), sketch.point(a).unwrap());
    let b = sketch.point(b).unwrap();
    assert!(solve(&mut sketch).ok());
    observe("projected-spline-recovers-the-saved-arc", update.dropped.len(), &[true], &[(a.x,a.y),(b.x,b.y)],
        &[(c.x-a.x).hypot(c.y-a.y)])
}

fn unbounded_support_replaces_arc() -> String {
    let mut sketch = Sketch::new();
    let (c, a, b) = (at!(sketch, 0., 0.), at!(sketch, 5., 0.), at!(sketch, 0., 5.));
    let link = sketch.add_link(LinkKind::Intersect, LinkSource::Body { body: "Rim".into() },
        &[LinkGeom::Arc { c, a, b }]).unwrap();
    let arc = sketch.link_curves(&link)[0];
    let old_id = sketch.curves[arc].id.clone();
    let CurveKind::Arc { a: start, b: tip, .. } = sketch.curves[arc].kind else { panic!() };
    let point = sketch.add_point(b, None).unwrap();
    let whole = sketch.add_constraint(Kind::ArcSweep { c: arc, value: std::f64::consts::FRAC_PI_2 }, None).unwrap();
    let support = sketch.add_constraint(Kind::Radius { c: arc, value: 5. }, None).unwrap();
    let contact = sketch.add_constraint(Kind::Coincident { p: point, q: tip }, None).unwrap();
    let outside = sketch.add_point(at!(sketch, 8., 1.), None).unwrap();
    let line = sketch.add_line_pts(start, outside, None).unwrap();
    let line_id = sketch.curves[line].id.clone();
    let update = sketch.update_link_detail(&link, &[LinkGeom::Circle(c, 5.)]).unwrap();
    let circle = sketch.curve_index(&old_id).unwrap();
    assert!(matches!(sketch.curves[circle].kind, CurveKind::Circle { .. }));
    assert!(solve(&mut sketch).ok());
    let start = sketch.curves[sketch.curve_index(&line_id).unwrap()].kind.ends().unwrap().0;
    let start = sketch.point(start).unwrap();
    let kept = [whole, support, contact].map(|id| sketch.constraints.iter().any(|constraint| constraint.id == id));
    observe("arc-to-circle-keeps-round-and-endpoint-attachments", update.dropped.len(), &kept, &[(start.x,start.y)], &[])
}

fn edge_on_duplicate() -> String {
    let mut sketch = Sketch::new();
    let (a, b) = (at!(sketch, 5., 5.), at!(sketch, 15., 5.));
    let link = sketch.add_link(LinkKind::Project, LinkSource::Face { body: "Plate".into(), at: Default::default() },
        &[LinkGeom::Line(a, b)]).unwrap();
    let line = sketch.link_curves(&link)[0];
    let (from, to) = sketch.curves[line].kind.ends().unwrap();
    let duplicate = sketch.add_line_pts(to, from, None).unwrap();
    sketch.curves[duplicate].link = Some(link.clone());
    let ids = [sketch.curves[line].id.clone(), sketch.curves[duplicate].id.clone()];
    let out = sketch.add_line(at!(sketch, 5., 3.), at!(sketch, 15., 3.), None, None, None).unwrap();
    let out_id = sketch.curves[out].id.clone();
    sketch.offsets.push(OffsetChain { sources: vec![(ids[0].clone(), true)], outputs: vec![out_id.clone()],
        distance: -2., closed: false, topology: None });
    sketch.refresh_offsets().unwrap();
    let update = sketch.update_link_detail(&link, &[LinkGeom::Line(a, at!(sketch, 17., 5.))]).unwrap();
    sketch.refresh_offsets().unwrap();
    let kept = ids.map(|id| sketch.curve_index(&id).is_some());
    let (p, q) = sketch.curves[sketch.curve_index(&out_id).unwrap()].kind.ends().unwrap();
    observe("duplicate-line-keeps-the-offset-source", update.dropped.len(), &kept,
        &[p,q].map(|point| { let p = sketch.point(point).unwrap(); (p.x,p.y) }), &[])
}

fn rectangle(sketch: &Sketch, x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<LinkGeom> {
    let points = [at!(sketch, x0, y0), at!(sketch, x1, y0), at!(sketch, x1, y1), at!(sketch, x0, y1)];
    (0..4).map(|i| LinkGeom::Line(points[i], points[(i + 1) % 4])).collect()
}

fn face_source() -> LinkSource {
    LinkSource::Face { body: "Plate".into(), at: Default::default() }
}

fn nested_rectangle() -> String {
    let mut sketch = Sketch::new();
    let old = [rectangle(&sketch, -38., -28., 38., 28.), rectangle(&sketch, -40., -30., 40., 30.)].concat();
    let new = [rectangle(&sketch, -41., -36., 41., 36.), rectangle(&sketch, -38., -33., 38., 33.)].concat();
    let link = sketch.add_link(LinkKind::Project, face_source(), &old).unwrap();
    let curves = sketch.link_curves(&link);
    let ids = curves.iter().map(|i| sketch.curves[*i].id.clone()).collect::<Vec<_>>();
    let (corner, _) = sketch.curves[curves[0]].kind.ends().unwrap();
    let witness = sketch.add_point(at!(sketch, -38., -28.), None).unwrap();
    let anchor = sketch.add_constraint(Kind::Coincident { p: witness, q: corner }, None).unwrap();
    let update = sketch.update_link_detail(&link, &new).unwrap();
    assert!(!update.rebuilt && solve(&mut sketch).ok());
    let kept = ids.iter().all(|id| sketch.curve_index(id).is_some()) &&
        sketch.constraints.iter().any(|constraint| constraint.id == anchor);
    let (inner, _) = sketch.curves[sketch.curve_index(&ids[0]).unwrap()].kind.ends().unwrap();
    let (outer, _) = sketch.curves[sketch.curve_index(&ids[4]).unwrap()].kind.ends().unwrap();
    let points = [inner, outer, witness].map(|index| { let p = sketch.point(index).unwrap(); (p.x, p.y) });
    observe("nested-rectangles-keep-boundary-and-constraint-identity", update.dropped.len(), &[kept], &points, &[])
}

fn stationary_hole() -> String {
    let mut sketch = Sketch::new();
    let (center, a, b) = (at!(sketch, 20., 15.), at!(sketch, 25., 15.), at!(sketch, 15., 15.));
    let arcs = [LinkGeom::Arc {c: center, a, b}, LinkGeom::Arc {c: center, a: b, b: a}];
    let mut initial = rectangle(&sketch, 0., 0., 40., 30.);
    initial.extend(arcs.clone());
    let link = sketch.add_link(LinkKind::Project, face_source(), &initial).unwrap();
    let ids = sketch.link_curves(&link).into_iter().skip(4).map(|i| sketch.curves[i].id.clone()).collect::<Vec<_>>();
    let mut resized = rectangle(&sketch, 0., 0., 50., 30.);
    resized.extend(arcs);
    let update = sketch.update_link_detail(&link, &resized).unwrap();
    assert!(!update.rebuilt);
    let arc = sketch.curve_index(&ids[0]).unwrap();
    let CurveKind::Arc { c, a, b } = sketch.curves[arc].kind else { panic!() };
    let points = [c, a, b].map(|i| { let p = sketch.point(i).unwrap(); (p.x, p.y) });
    observe("stationary-hole-keeps-the-shared-arc-center", update.dropped.len(), &[true], &points, &[])
}

fn rounded_boundaries() -> String {
    let mut sketch = Sketch::new();
    let rounded = |x: f64, y: f64, r: f64| {
        let centers = [(x-r, -y+r), (x-r, y-r), (-x+r, y-r), (-x+r, -y+r)];
        let directions = [(0., -1.), (1., 0.), (0., 1.), (-1., 0.)];
        let at_station = |i: usize, d: usize| {
            let ((cx, cy), (dx, dy)) = (centers[i], directions[d]);
            at!(sketch, cx + r * dx, cy + r * dy)
        };
        (0..4).flat_map(|i| {
            let (cx, cy) = centers[i];
            let a = at_station(i, i);
            [LinkGeom::Line(at_station((i+3)%4, i), a),
                LinkGeom::Arc { c: at!(sketch, cx, cy), a, b: at_station(i, (i+1)%4) }]
        }).collect::<Vec<_>>()
    };
    let old = [rounded(38., 28., 2.), rounded(40., 30., 4.)].concat();
    let fresh = [rounded(41., 36., 4.), rounded(38., 33., 1.)].concat();
    let link = sketch.add_link(LinkKind::Project, face_source(), &old).unwrap();
    let ids = sketch.link_curves(&link).into_iter().map(|i| sketch.curves[i].id.clone()).collect::<Vec<_>>();
    let update = sketch.update_link_detail(&link, &fresh).unwrap();
    assert!(!update.rebuilt && ids.iter().all(|id| sketch.curve_index(id).is_some()));
    let points = [1, 9].into_iter().flat_map(|j| {
        let i = sketch.curve_index(&ids[j]).unwrap();
        let CurveKind::Arc { c, a, b } = sketch.curves[i].kind else { panic!() };
        [c, a, b].map(|p| { let p = sketch.point(p).unwrap(); (p.x, p.y) })
    }).collect::<Vec<_>>();
    observe("nested-rounded-boundaries-keep-their-arc-roles", update.dropped.len(), &[true], &points, &[])
}

fn ambiguous_face(name: &str) -> String {
    let mut sketch = Sketch::new();
    let old = if name == "siblings" {
        vec![LinkGeom::Circle(at!(sketch, 0., 0.), 10.), LinkGeom::Circle(at!(sketch, -2., 0.), 1.),
            LinkGeom::Circle(at!(sketch, 2., 0.), 1.)]
    } else if name == "large-circle-crossing" {
        let distant = (1e8 + 10.) * std::f64::consts::FRAC_1_SQRT_2;
        vec![LinkGeom::Circle(at!(sketch, 0., 0.), 1e8), LinkGeom::Circle(at!(sketch, distant, distant), 2.)]
    } else if name == "large-line-crossing" {
        let mut rectangle = rectangle(&sketch, -1e8, 1., 1e8, 10.);
        rectangle.push(LinkGeom::Circle(at!(sketch, 1e6, 5.), 2.));
        rectangle
    } else if name == "nearby-bowtie-crossing" {
        rectangle(&sketch, -10., -10., 10., 10.)
    } else {
        vec![LinkGeom::Circle(at!(sketch, 0., 0.), 10.), LinkGeom::Circle(at!(sketch, 0., 0.), 1.)]
    };
    let mut fresh = old.clone();
    match name {
        "siblings" => {
            fresh[1] = LinkGeom::Circle(at!(sketch, 0., -2.), 1.);
            fresh[2] = LinkGeom::Circle(at!(sketch, 0., 2.), 1.);
        }
        "large-circle-crossing" => {
            let crossing = (1e8 + 1.) * std::f64::consts::FRAC_1_SQRT_2;
            fresh[1] = LinkGeom::Circle(at!(sketch, crossing, crossing), 2.);
        }
        "large-line-crossing" => fresh[4] = LinkGeom::Circle(at!(sketch, 1e6, 0.), 2.),
        "nearby-bowtie-crossing" => {
            let points = [(0.,0.), (0.04,0.04), (0.,0.04), (0.04,0.), (9e8,0.), (9e8,10.), (0.,10.)];
            fresh = (0..points.len()).map(|i| {
                let ((x,y),(u,v)) = (points[i], points[(i+1)%points.len()]);
                LinkGeom::Line(at!(sketch, x, y), at!(sketch, u, v))
            }).collect();
        }
        "touching" => fresh[1] = LinkGeom::Circle(at!(sketch, 9., 0.), 1.),
        "crossed" => fresh[1] = LinkGeom::Circle(at!(sketch, 11., 0.), 1.),
        _ => panic!("unknown fixture"),
    }
    let link = sketch.add_link(LinkKind::Project, face_source(), &old).unwrap();
    let previous = sketch.clone();
    let accepted = sketch.update_link_detail(&link, &fresh).is_ok();
    assert!(!accepted && sketch.link(&link).unwrap().lost);
    assert_eq!(sketch.points, previous.points);
    assert_eq!(sketch.curves, previous.curves);
    observe(name, 0, &[accepted], &[], &[])
}

fn shared_corner() -> String {
    let mut sketch = Sketch::new();
    let boundary = |x: f64| [rectangle(&sketch, 0., 0., 50., 40.), rectangle(&sketch, 15., 10., 30., 25.),
        rectangle(&sketch, x, 25., x + 6., 31.)].concat();
    let (initial, overlap) = (boundary(30.), boundary(29.));
    let shifted = |offset: f64| initial.iter().map(|g| {
        let LinkGeom::Line(a, b) = *g else { panic!() };
        LinkGeom::Line(at!(sketch, a.x + offset, a.y), at!(sketch, b.x + offset, b.y))
    }).collect::<Vec<_>>();
    let (noise, move_all) = (shifted(3e-9), shifted(5e-7));
    let link = sketch.add_link(LinkKind::Project, face_source(), &initial).unwrap();
    let saved = sketch.clone();
    let corner = sketch.link_points(&link).into_iter().find(|&p| sketch.point(p) == Some(at!(sketch, 30., 25.))).unwrap();
    let accepted = sketch.update_link_detail(&link, &noise).is_ok();
    assert!(accepted && sketch.points == saved.points);
    let after_noise = sketch.point(corner).unwrap();
    let moved = sketch.update_link_detail(&link, &move_all).is_ok();
    let after_move = sketch.point(corner).unwrap();
    assert!(moved && (after_move.x - (30. + 5e-7)).abs() < 1e-12);
    let saved = sketch.clone();
    let crossed = sketch.update_link_detail(&link, &overlap).is_ok();
    assert!(accepted && !crossed && sketch.points == saved.points && sketch.curves == saved.curves);
    assert_eq!(sketch.link_points(&link).len(), 11);
    observe("shared-corner-is-valid-but-overlap-is-refused", 0, &[accepted, moved, crossed],
        &[(after_noise.x, after_noise.y), (after_move.x, after_move.y)], &[])
}

fn main() {
    let mut cases = vec![trim_corners(), named_edge(), rings(false), rings(true), saved_halves(), saved_arc(),
        unbounded_support_replaces_arc(), edge_on_duplicate(), nested_rectangle(), stationary_hole(), rounded_boundaries(), shared_corner()];
    cases.extend(["siblings", "touching", "crossed", "large-circle-crossing", "large-line-crossing", "nearby-bowtie-crossing"].map(ambiguous_face));
    println!("[{}]", cases.join(","));
}
