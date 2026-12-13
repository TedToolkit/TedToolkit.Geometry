//! Replays the stadium, kinked-wall, and overhanging-boss cases in solidcore-ops/tests/tangent_chain.rs.

use solidcore_ops::{
    Body, Order, make_box,
    blend::tangent_chain,
    boolean::{BooleanOp, boolean},
    sweep::{Curve, DraftCorner, extrude},
    tangent::{Chain, tangent_face_chain_ordered},
};
use solidcore_record::brep::{Brep, Surface};
use std::f64::consts::{FRAC_PI_2, PI};

const ANGLE: f64 = 0.5 * PI / 180.0;

pub(crate) fn main() {
    let body = stadium(0., 20., 0., 0., 4., true);
    let (record, order) = capture("stadium", &body);
    let front = pick_edge(&record, [0., 0., 4.], [20., 0., 4.]);
    let back = pick_edge(&record, [20., 10., 4.], [0., 10., 4.]);
    let bottom = pick_edge(&record, [0., 0., 0.], [20., 0., 0.]);
    edges("edges-stadium", &body, &order, &[front], &[]);
    edges("edges-stadium-skip", &body, &order, &[front], &[back, back]);
    edges("edges-stadium-picks", &body, &order, &[bottom, front, bottom], &[front, back]);
    let front_wall = pick_plane(&record, 1, 0.);
    let top_cap = pick_plane(&record, 2, 4.);
    faces("faces-stadium", &body, &order, &[front_wall], ANGLE);
    faces("faces-stadium-picks", &body, &order, &[top_cap, front_wall, top_cap], ANGLE);

    let sheet = stadium(0., 20., 0., 0., 4., false);
    let (record, order) = capture("sheet", &sheet);
    let front = pick_edge(&record, [0., 0., 4.], [20., 0., 4.]);
    edges("edges-sheet", &sheet, &order, &[front], &[]);

    let cube = make_box([0.; 3], [10., 6., 4.]).unwrap();
    let (record, order) = capture("box", &cube);
    let front = pick_edge(&record, [0., 0., 4.], [10., 0., 4.]);
    edges("edges-box", &cube, &order, &[front], &[]);
    faces("faces-box", &cube, &order, &[pick_plane(&record, 2, 4.)], ANGLE);

    let points = [
        [0., 0., 0.], [10., 0., 0.], [20., 0.052_360_356_057_001_275, 0.],
        [20., 12., 0.], [0., 12., 0.],
    ];
    let curves: Vec<_> = points.iter().zip(points.iter().cycle().skip(1))
        .map(|(start, end)| Curve::Line { start: *start, end: *end }).collect();
    let kink = extrude(&curves, [0., 0., 1.], 4., 0., DraftCorner::default(), true).unwrap();
    let (record, order) = capture("kink", &kink);
    let front = pick_plane(&record, 1, 0.);
    for (key, angle) in [("faces-kink-above", ANGLE), ("faces-kink-below", 0.2 * PI / 180.),
        ("faces-kink-level", 0.3 * PI / 180.)] {
        faces(key, &kink, &order, &[front], angle);
    }

    for width in [140, 145, 250] {
        let width_mm = f64::from(width);
        let plate = make_box([-0.5 * width_mm, -0.5 * width_mm, 0.], [width_mm, width_mm, 10.]).unwrap();
        let boss = stadium(-20., 20., -5., 10., 10., true);
        let body = boolean(plate, boss, BooleanOp::Union).unwrap().unwrap();
        let (record, order) = capture(&format!("boss-{width}"), &body);
        let back = pick_edge(&record, [20., 5., 20.], [-20., 5., 20.]);
        edges(&format!("edges-boss-{width}"), &body, &order, &[back], &[]);
    }

    let plate = make_box([-40., 0., 0.], [80., 40., 10.]).unwrap();
    let boss = stadium(-20., 20., -5., 10., 10., true);
    let overhang = boolean(plate, boss, BooleanOp::Union).unwrap().unwrap();
    let (record, order) = capture("overhang", &overhang);
    let back = pick_edge(&record, [20., 5., 10.], [-20., 5., 10.]);
    edges("edges-overhang", &overhang, &order, &[back], &[]);
}

fn stadium(left: f64, right: f64, y: f64, z: f64, height: f64, capped: bool) -> Body {
    let arc = |x, start, end| Curve::Arc {
        center: [x, y + 5., z], axis: [0., 0., 1.], reference: [1., 0., 0.],
        radius: 5., start, end,
    };
    let curves = [
        Curve::Line { start: [left, y, z], end: [right, y, z] },
        arc(right, -FRAC_PI_2, FRAC_PI_2),
        Curve::Line { start: [right, y + 10., z], end: [left, y + 10., z] },
        arc(left, FRAC_PI_2, 1.5 * PI),
    ];
    extrude(&curves, [0., 0., 1.], height, 0., DraftCorner::default(), capped).unwrap()
}

fn capture(key: &str, body: &Body) -> (Brep, Order) {
    let (record, order) = body.to_record().unwrap();
    println!("{key}\t{}", serde_json::to_string(&record).unwrap());
    (record, order)
}

fn pick_edge(record: &Brep, start: [f64; 3], end: [f64; 3]) -> usize {
    let near = |id: u32, p: [f64; 3]| {
        record.vertices[id as usize].point.iter().zip(p).all(|(a, b)| (a - b).abs() < 1e-9)
    };
    record.edges.iter().position(|e| {
        let [a, b] = e.vertices;
        (near(a, start) && near(b, end)) || (near(a, end) && near(b, start))
    }).unwrap()
}

fn pick_plane(record: &Brep, axis: usize, coordinate: f64) -> usize {
    record.faces.iter().position(|f| matches!(&f.surface, Surface::Plane { origin, u_axis, v_axis, .. }
        if (origin[axis] - coordinate).abs() < 1e-9 && u_axis[axis].abs() < 1e-9 && v_axis[axis].abs() < 1e-9)).unwrap()
}

fn edges(key: &str, body: &Body, order: &Order, picks: &[usize], skipped: &[usize]) {
    let chain = tangent_chain(body, Some(order), picks, skipped, ANGLE).unwrap_or_else(|e| panic!("{key}: {e:?}"));
    row(key, ANGLE, picks, skipped, &chain);
}

fn faces(key: &str, body: &Body, order: &Order, picks: &[usize], angle: f64) {
    let chain = tangent_face_chain_ordered(body, order, picks, angle).unwrap_or_else(|e| panic!("{key}: {e:?}"));
    row(key, angle, picks, &[], &chain);
}

fn row(key: &str, angle: f64, picks: &[usize], skipped: &[usize], chain: &Chain) {
    print!("{key}\t{angle:.17e}");
    for group in [picks, skipped, &chain.members, &chain.undecided] {
        print!("\t{}", group.len());
        for value in group {
            print!("\t{value}");
        }
    }
    println!();
}
