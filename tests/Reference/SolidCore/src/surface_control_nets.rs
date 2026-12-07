use solidcore::{
    Kernel, Vec3,
    nurbs::{
        b_spline_surface::BSplineSurface, geom::Rectangle, knots::clamped_uniform, math::{CPoint, NOW},
        srf_basic::{Direction, Surface as NurbSurface}, srf_deviation::certified_distance,
        srf_tool::{p1::insert_knots, p2::elevate_degree},
    },
    surface::surface::Surface,
    topology::brep::sheet::sheet_on,
};
use solidcore_ops::{
    body::{Body, make_box, make_cone, make_cylinder, make_sphere, make_torus},
    surface_cvs::{Falloff, Net, Picks, Shape, control_net, face_net, move_cvs, move_net, net_weights, rebuild},
    sweep::{Curve, DraftCorner, extrude},
};
use solidcore_record::brep::{Brep, Loop, Surface as RecordSurface};

const KNOTS: [f64; 7] = [0., 0., 0., 0.5, 1., 1., 1.];
const UNCLAMPED: [f64; 7] = [-1., -0.5, 0., 0.5, 1., 1.5, 2.];
const TOL: f64 = 1e-7;
const DELTA: [f64; 3] = [0.125, -0.25, 0.5];
const SMOOTH: Option<Falloff> = Some(Falloff { radius: 2, shape: Shape::Smooth });
const LINEAR: Option<Falloff> = Some(Falloff { radius: 2, shape: Shape::Linear });

fn spline(close_u: bool, close_v: bool, pole: bool, seam_gap: f64, clamped: bool, rational: bool) -> BSplineSurface {
    let points = (0..4).map(|i| (0..4).map(|j| {
        let u = if close_u && i == 3 { 0. } else { i as f64 };
        let v = if close_v && j == 3 { 0. } else { j as f64 };
        let point = if pole && j == 0 { Vec3::new(0., 0., -2.) }
            else { Vec3::new(u + if i == 3 { seam_gap } else { 0. }, v, u * v * 0.0625) };
        let w = if rational { 1. + ((i + j) % 3) as f64 * 0.25 } else { NOW };
        CPoint::weighted(point, w)
    }).collect()).collect();
    let knots_u = if clamped { KNOTS } else { UNCLAMPED };
    BSplineSurface::from_nurb(NurbSurface::new(points, 2, 2, knots_u.to_vec(), KNOTS.to_vec()).unwrap(), false)
}

pub(super) fn run() {
    for (name, surface, tolerance) in [
        ("surface-cv-open", spline(false, false, false, 0., true, false), TOL),
        ("surface-cv-double-seam", spline(true, true, false, 0., true, true), TOL),
        ("surface-cv-seam-pole", spline(true, false, true, 0., true, true), TOL),
        ("surface-cv-unclamped", spline(true, false, true, 0., false, true), TOL),
        ("surface-cv-near-seam", spline(true, false, false, 0.0001, true, false), 0.0002),
        ("surface-cv-outside-seam", spline(true, false, false, 0.0001, true, false), 0.00005),
    ] {
        super::row(name, ties(&surface.net_ties(tolerance).unwrap()));
    }
    for (name, picks, falloff) in [
        ("surface-cv-point-falloff", Picks::Cvs(vec![(0, 1), (3, 3), (0, 1)]), SMOOTH),
        ("surface-cv-row-falloff", Picks::Rows(vec![0, 3]), LINEAR),
        ("surface-cv-column-falloff", Picks::Columns(vec![0]), SMOOTH),
        ("surface-cv-hard-falloff", Picks::Cvs(vec![(1, 2)]), None),
    ] {
        super::row(name, net_weights(4, 4, &picks, falloff).unwrap());
    }

    let (open, _) = sheet_on(&mut Kernel::default(), Surface::from(spline(false, false, false, 0., true, true)), TOL).unwrap();
    let open = Body::from_kernel(open).to_record().unwrap().0;
    let moved = move_cvs(&open, &[((1, 2), [1., 2., 1.]), ((3, 3), [3., 3., 1.])]).unwrap();
    emit("surface-cv-open-absolute", &control_net(&moved).unwrap());
    emit_boundary("surface-cv-open-absolute-boundary", &moved);
    let moved = move_net(&open, &Picks::Rows(vec![0, 3]), DELTA, LINEAR).unwrap();
    emit("surface-cv-open-displaced", &control_net(&moved).unwrap());
    emit_boundary("surface-cv-open-displaced-boundary", &moved);

    let sphere = make_sphere([0.; 3], 5.).unwrap().to_record().unwrap().0;
    let original = control_net(&sphere).unwrap();
    // An empty edit returns the editable sheet with its exact spline form and parameterization.
    let editable = move_cvs(&sphere, &[]).unwrap();
    let RecordSurface::RationalSpline { u_knots: u, v_knots: v, .. } = &editable.faces[0].surface else {
        panic!("expected a rational sphere form")
    };
    super::row("surface-cv-sphere-knots", [u.len() as f64].into_iter().chain(u.iter().copied()).chain(v.iter().copied()));
    emit("surface-cv-sphere-original", &original);
    let pole = [0.125, -0.25, -5.];
    let moved = move_cvs(&sphere, &[((0, 0), [0., 0., -4.]), ((3, 0), pole)]).unwrap();
    emit("surface-cv-sphere-absolute", &control_net(&moved).unwrap());
    emit_boundary("surface-cv-sphere-absolute-boundary", &moved);
    let moved = move_net(&sphere, &Picks::Cvs(vec![(0, 0), (1, 2)]), DELTA, SMOOTH).unwrap();
    emit("surface-cv-sphere-displaced", &control_net(&moved).unwrap());
    emit_boundary("surface-cv-sphere-displaced-boundary", &moved);

    super::row("surface-cv-invalid", [
        net_weights(4, 4, &Picks::Cvs(vec![]), SMOOTH).is_err(),
        net_weights(4, 4, &Picks::Rows(vec![4]), SMOOTH).is_err(),
        net_weights(4, 4, &Picks::Columns(vec![4]), SMOOTH).is_err(),
        move_cvs(&open, &[((4, 0), [0.; 3])]).is_err(),
        move_cvs(&open, &[((0, 0), [1e9 + 1., 0., 0.])]).is_err(),
        move_net(&open, &Picks::Rows(vec![3]), [1e9, 0., 0.], None).is_err(),
    ].map(|value| if value { 1. } else { 0. }));

    editable_sheets();
    deviation_and_rebuild();
}

fn ties(groups: &[Vec<(usize, usize)>]) -> impl Iterator<Item = f64> + '_ {
    [groups.len() as f64].into_iter().chain(groups.iter().flat_map(|group|
        [group.len() as f64].into_iter().chain(group.iter().flat_map(|&(u, v)| [u as f64, v as f64]))))
}

fn emit(name: &str, net: &Net) {
    super::row(name, [net.rows as f64, net.cols as f64, net.weights.len() as f64].into_iter()
        .chain(net.points.iter().flatten().copied()).chain(net.weights.iter().copied()).chain(ties(&net.ties)));
}

fn emit_boundary(name: &str, sheet: &Brep) {
    let [face] = sheet.faces.as_slice() else { panic!("expected one face") };
    let [Loop::Edges { edges }] = face.loops.as_slice() else { panic!("expected one edge loop") };
    super::row(name, [sheet.vertices.len() as f64, sheet.edges.len() as f64, edges.len() as f64]);
}

fn editable_sheets() {
    for (name, body) in [
        ("editable-control-cylinder", make_cylinder([0.; 3], 5., 8.).unwrap()),
        ("editable-control-cone", make_cone([0.; 3], 5., 0., 8.).unwrap()),
        ("editable-control-torus", make_torus([0.; 3], 10., 3.).unwrap()),
    ] {
        let record = body.to_record().unwrap().0;
        let index = record.faces.iter().position(|face| matches!(face.surface,
            RecordSurface::Cylinder { .. } | RecordSurface::Cone { .. } | RecordSurface::Torus { .. })).unwrap();
        emit(name, &face_net(&record, index).unwrap());
    }

    let quad = make_box([0.; 3], [4., 3., 2.]).unwrap().to_record().unwrap().0;
    let tri = prism(&[[0.; 3], [4., 0., 0.], [0., 3., 0.]]);
    for (name, record, sides) in [
        ("editable-control-quad", quad, 4), ("editable-control-triangle", tri, 3)
    ] {
        let face = bottom_face(&record, sides);
        emit(name, &face_net(&record, face).unwrap());
    }

    let dart = prism(&[[0.; 3], [4., 0., 0.], [1., 0.5, 0.], [0., 3., 0.]]);
    let disk = make_cylinder([0.; 3], 5., 8.).unwrap().to_record().unwrap().0;
    super::row("editable-control-refusals", [
        face_net(&dart, bottom_face(&dart, 4)).is_err(),
        face_net(&disk, bottom_face(&disk, 1)).is_err(),
        face_net(&disk, disk.faces.len()).is_err(),
    ].map(|value| if value { 1. } else { 0. }));
}

fn prism(points: &[[f64; 3]]) -> Brep {
    let profile: Vec<_> = points.iter().zip(points.iter().cycle().skip(1))
        .map(|(&start, &end)| Curve::Line { start, end }).collect();
    extrude(&profile, [0., 0., 1.], 2., 0., DraftCorner::Curvature, true)
        .unwrap().to_record().unwrap().0
}

fn bottom_face(record: &Brep, sides: usize) -> usize {
    record.faces.iter().position(|face| {
        let [Loop::Edges { edges }] = face.loops.as_slice() else { return false };
        edges.len() == sides && edges.iter().all(|used| {
            let edge = &record.edges[used.edge as usize];
            edge.vertices.iter().all(|&i| record.vertices[i as usize].point[2] == 0.)
        })
    }).unwrap()
}

fn deviation_and_rebuild() {
    let points = (0..5).map(|i| (0..4).map(|j| {
        let (x, y) = (f64::from(i) * 2., f64::from(j) * 3.);
        let z = f64::from((i * j) % 3) - f64::from(j) * 0.5;
        CPoint::from_point(Vec3::new(x, y, z))
    }).collect()).collect();
    let hill = NurbSurface::new(points, 3, 3, clamped_uniform(5, 3).unwrap(), clamped_uniform(4, 3).unwrap()).unwrap();
    let inserted = insert_knots(&hill, &[0.3, 0.7], Direction::U).unwrap();
    let elevated = elevate_degree(&hill, 2, Direction::V).unwrap();
    let mut moved = hill.clone();
    moved.cpt_mut(2, 1).unwrap().z += 1.;
    let mut far = hill.clone();
    let mut far_moved = moved.clone();
    for i in 0..5 {
        for j in 0..4 {
            far.cpt_mut(i, j).unwrap().x += 1e9;
            far_moved.cpt_mut(i, j).unwrap().x += 1e9;
        }
    }
    super::row("surface-deviation-certificate", [
        certified_distance(&hill, &hill).unwrap(),
        certified_distance(&hill, &inserted).unwrap(),
        certified_distance(&hill, &elevated).unwrap(),
        certified_distance(&hill, &moved).unwrap(),
        certified_distance(&far, &far_moved).unwrap(),
    ]);

    let mut retimed = hill.clone();
    let box_ = Rectangle { ul: 2., ur: 8., vb: -4., vt: 10. };
    retimed.reparam_to_interval(box_, Direction::U).unwrap();
    retimed.reparam_to_interval(box_, Direction::V).unwrap();
    let (sheet, _) = sheet_on(&mut Kernel::default(), Surface::from(BSplineSurface::from_nurb(retimed.clone(), false)), TOL).unwrap();
    let sheet = Body::from_kernel(sheet).to_record().unwrap().0;
    let (own, own_bound) = rebuild(&sheet, 3, 3, 2, 1, 1e-8).unwrap();
    let (fitted, fitted_bound) = rebuild(&sheet, 2, 2, 2, 2, 10.).unwrap();
    let refused = rebuild(&sheet, 2, 2, 2, 2, 1e-6).unwrap_err();
    let solidcore_ops::Error::PastTolerance { bound: refused_bound } = refused else { panic!("expected tolerance refusal") };
    super::row("surface-rebuild-bounds", [own_bound, fitted_bound, refused_bound]);
    emit("surface-rebuild-own", &control_net(&own).unwrap());
    emit("surface-rebuild-coarse", &control_net(&fitted).unwrap());
    let mut rational = hill.clone();
    rational.non_rat_to_rat();
    super::row("surface-rebuild-refusals", [
        certified_distance(&hill, &rational).is_err(),
        certified_distance(&hill, &retimed).is_err(),
        rebuild(&sheet, 0, 3, 1, 1, 1.).is_err(),
        rebuild(&sheet, 3, 3, 0, 1, 1.).is_err(),
        rebuild(&sheet, 1, 1, 1, 1, 1.).is_err(),
        rebuild(&sheet, 3, 3, 1, 1, f64::NAN).is_err(),
    ].map(|value| if value { 1. } else { 0. }));
}
