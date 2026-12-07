use solidcore::{
    Kernel, Vec3,
    nurbs::{
        b_spline_surface::BSplineSurface, crv_basic::Boundary, math::{CPoint, NOW},
        srf_basic::{Direction, Surface as NurbSurface}, srf_seam::{Seam, SeamMismatch, seam_twins},
        srf_tool::p1::insert_knots,
    },
    surface::surface::Surface,
    topology::brep::sheet::sheet_on,
};
use solidcore_ops::{
    body::Body, stitch::sew,
    surface_cvs::{Falloff, Net, Picks, Shape, face_net, move_face_cvs, move_face_net, tied_points},
};
use solidcore_record::brep::Brep;

const LINEAR: [f64; 4] = [0., 0., 1., 1.];
const CUBIC: [f64; 8] = [0., 0., 0., 0., 1., 1., 1., 1.];
const RETIMED: [f64; 8] = [2., 2., 2., 2., 7., 7., 7., 7.];
const ROW: [[f64; 3]; 4] = [[0.; 3], [1., 0., 0.5], [2., 0., -0.5], [3., 0., 0.]];
const TOL: f64 = 1e-7;

pub(super) fn run() {
    let plain = ruled(false, false, LINEAR.to_vec(), CUBIC.to_vec(), None, 0.);
    let five_knots = vec![0., 0., 0., 0., 0.5, 1., 1., 1., 1.];
    let five = ruled(false, false, LINEAR.to_vec(), five_knots.clone(), None, 0.);
    let weighted_closed = ruled(false, true, LINEAR.to_vec(), CUBIC.to_vec(), Some([1., 0.5, 0.75, 1.]), 0.);
    for (name, first, second) in [
        ("same", &plain, ruled(false, false, LINEAR.to_vec(), CUBIC.to_vec(), None, 0.)),
        ("reversed", &plain, ruled(true, false, LINEAR.to_vec(), RETIMED.to_vec(), None, 0.)),
        ("closed-weights", &weighted_closed, ruled(true, true, LINEAR.to_vec(), RETIMED.to_vec(), Some([4., 2., 3., 4.]), 0.)),
        ("unclamped", &plain, ruled(false, false, vec![0., 1., 2., 3.], CUBIC.to_vec(), None, 0.)),
        ("degree", &plain, ruled(false, false, LINEAR.to_vec(), vec![0., 0., 0., 0.5, 1., 1., 1.], None, 0.)),
        ("count", &plain, five.clone()),
        ("knots", &five, ruled(false, false, LINEAR.to_vec(), vec![0., 0., 0., 0., 0.4, 1., 1., 1., 1.], None, 0.)),
        ("weights", &plain, ruled(false, false, LINEAR.to_vec(), CUBIC.to_vec(), Some([1., 1., 2., 1.]), 0.)),
        ("points", &plain, ruled(false, false, LINEAR.to_vec(), CUBIC.to_vec(), None, 0.125)),
    ] {
        let seam = seam_twins(first, Boundary::Left, &second, Boundary::Left, TOL).unwrap();
        let name = format!("control-seam-{name}");
        match seam {
            Seam::Tied(pairs) => super::row(&name, [0., pairs.len() as f64].into_iter()
                .chain(pairs.into_iter().flat_map(|((a, b), (c, d))| [a as f64, b as f64, c as f64, d as f64]))),
            Seam::Mismatched(why) => super::row(&name, mismatch(why)),
        }
    }

    let body = sewn(false);
    let seams = tied_points(&body).unwrap();
    let [seam] = seams.as_slice() else { panic!("expected one shared edge") };
    super::row("control-seam-body", [body.faces.len() as f64, body.edges.len() as f64, body.vertices.len() as f64,
        seam.ties.as_ref().unwrap().len() as f64]);
    let lower = lower_face(&body);
    let upper = 1 - lower;
    let absolute = move_face_cvs(&body, lower, &[((2, 1), [1., 1., 1.25])]).unwrap();
    let soft = move_face_net(&body, lower, &Picks::Cvs(vec![(1, 1)]), [0., 0., 0.5],
        Some(Falloff { radius: 1, shape: Shape::Linear })).unwrap();
    let interior = move_face_cvs(&body, lower, &[((1, 1), [1., 0.5, 0.75])]).unwrap();
    for (name, moved) in [("absolute", absolute), ("soft", soft), ("interior", interior)] {
        emit_net(&format!("control-seam-{name}-lower"), &face_net(&moved, lower).unwrap());
        emit_net(&format!("control-seam-{name}-upper"), &face_net(&moved, upper).unwrap());
    }
    let unequal = sewn(true);
    let result = move_face_cvs(&unequal, lower_face(&unequal), &[((2, 1), [1., 1., 1.25])]).unwrap_err();
    let solidcore_ops::Error::SeamMismatch { why, .. } = result else { panic!("expected a seam mismatch") };
    super::row("control-seam-body-mismatch", mismatch(why));
}

fn mismatch(why: SeamMismatch) -> Vec<f64> {
    match why {
        SeamMismatch::Unclamped { a: true } => vec![1.],
        SeamMismatch::Unclamped { a: false } => vec![2.],
        SeamMismatch::Degree { a, b } => vec![3., a as f64, b as f64],
        SeamMismatch::KnotCount { a, b } => vec![4., a as f64, b as f64],
        SeamMismatch::Knots { index } => vec![5., index as f64],
        SeamMismatch::Weights { index } => vec![6., index as f64],
        SeamMismatch::Points { index, gap } => vec![7., index as f64, gap],
        _ => panic!("unexpected mismatch"),
    }
}

fn ruled(reversed: bool, closed: bool, u: Vec<f64>, v: Vec<f64>, weights: Option<[f64; 4]>, gap: f64) -> NurbSurface {
    let count = if v.len() == 9 { 5 } else { 4 };
    let rows = (0..2).map(|i| (0..count).map(|column| {
        let j = if reversed { count - column - 1 } else { column };
        let identity = if closed && j == 3 { 0 } else { j.min(3) };
        let mut xyz = ROW[identity];
        xyz[1] = f64::from(i);
        if j == 2 { xyz[2] += gap; }
        CPoint::weighted(Vec3::from(xyz), weights.map_or(NOW, |w| w[j]))
    }).collect()).collect();
    let degree = v.len() - count - 1;
    NurbSurface::new(rows, 1, degree, u, v).unwrap()
}

fn panel(upper: bool, insert: bool) -> Body {
    let points = (0..3).map(|i| (0..4).map(|j| {
        let y = if upper { 1. } else { 0. } + f64::from(i) * 0.5;
        let z = if y == 1. { ROW[j][2] } else { f64::from(i) * (j % 2) as f64 * 0.0625 };
        CPoint::from_point(Vec3::new(j as f64, y, z))
    }).collect()).collect();
    let mut spline = NurbSurface::new(points, 2, 3, vec![0., 0., 0., 1., 1., 1.],
        if upper { RETIMED } else { CUBIC }.to_vec()).unwrap();
    if insert { spline = insert_knots(&spline, &[4.5], Direction::V).unwrap(); }
    let (body, _) = sheet_on(&mut Kernel::default(), Surface::from(BSplineSurface::from_nurb(spline, false)), TOL).unwrap();
    Body::from_kernel(body)
}

fn sewn(mismatch: bool) -> Brep {
    sew(&[&panel(false, false), &panel(true, mismatch)], TOL).unwrap().body.to_record().unwrap().0
}

fn lower_face(body: &Brep) -> usize {
    (0..body.faces.len()).find(|&face| face_net(body, face).unwrap().points.iter().any(|p| p[1] == 0.)).unwrap()
}

fn emit_net(name: &str, net: &Net) {
    super::row(name, [net.rows as f64, net.cols as f64].into_iter().chain(net.points.iter().flatten().copied()));
}
