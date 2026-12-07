use solidcore::{
    Kernel, Vec3,
    nurbs::{
        b_spline_surface::BSplineSurface, crv_basic::Boundary, math::CPoint, srf_basic::Surface as NurbSurface,
        srf_match::{MatchOrder, MatchRows, match_boundary},
    },
    surface::surface::Surface,
    topology::brep::sheet::sheet_on,
};
use solidcore_ops::{body::Body, surface_cvs::{SeamBounds, control_net, match_edge}};
use solidcore_record::brep::{Brep, Curve2, Loop};

const U: [f64; 4] = [2., 2., 8., 8.];
const V: [f64; 4] = [-4., -4., 1., 1.];
const C: f64 = 9.993_908_270_190_958;
const S: f64 = 0.348_994_967_025_009_7;

pub(super) fn run() {
    let a = flat(1.);
    let b = flat(0.);
    let target = panel(&[(0., 0.), (-10., 0.)], &[0., 10.], &[0., 0.], vec![2., 2., 7., 7.], 1);
    let inclined = panel(&[(0., 0.), (-C, S)], &[0., 10.], &[0., 0.], vec![2., 2., 7., 7.], 1);
    let arc = panel(&[(0., 0.), (-5., 0.), (-10., -2.)], &[0., 10.], &[0., 0.], vec![2., 2., 7., 7.], 1);
    let mut reversed = panel(&[(-10., -2.), (-5., 0.), (0., 0.)], &[10., 7., 3., 0.],
        &[0., 0.25, 0.125, 0.], vec![2., 2., 2., 3.25, 7., 7., 7.], 2);
    reversed.swap_uv();
    let crease = panel(&[(0., 0.), (-10., 0.)], &[0., 5., 10.], &[0., 0.125, 0.75],
        vec![2., 2., 4.5, 7., 7.], 1);
    for (name, src, other, side, order, count, blend) in [
        ("position-one", &a, &target, Boundary::Left, MatchOrder::G0, 1, 0.5),
        ("position-three", &a, &target, Boundary::Left, MatchOrder::G0, 3, 0.5),
        ("tangent", &b, &inclined, Boundary::Left, MatchOrder::G1, 2, 0.5),
        ("curvature", &b, &arc, Boundary::Left, MatchOrder::G2, 3, 0.5),
        ("reversed-refinement", &b, &reversed, Boundary::Top, MatchOrder::G2, 3, 0.5),
        ("crease", &a, &crease, Boundary::Left, MatchOrder::G0, 2, 0.5),
    ] {
        let result = match_boundary(src, Boundary::Left, other, side, order, MatchRows { rows: count, blend }).unwrap();
        let measurements = [result.before.gap, result.before.angle, result.before.curvature,
            result.after.gap, result.after.angle, result.after.curvature];
        super::row(&format!("boundary-match-{name}-measure"), measurements.into_iter().chain(result.moved));
        let surface = result.surface;
        super::row(&format!("boundary-match-{name}-net"),
            [surface.p() as f64, surface.q() as f64, surface.u_knots().len() as f64, surface.v_knots().len() as f64].into_iter()
                .chain(surface.u_knots().iter().copied()).chain(surface.v_knots().iter().copied())
                .chain(surface.rows().flatten().flat_map(|p| [p.x, p.y, p.z])));
    }

    let source = sheet(b.clone());
    let other = sheet(arc.clone());
    let edge = minimum_u(&source, U[0]);
    let other_edge = minimum_u(&other, -2.);
    let held = SeamBounds { gap: 1e-9, angle: 1e-9, curvature: 1e-9 };
    let (matched, seam) = match_edge(&source, edge, &other, other_edge, MatchOrder::G2, MatchRows { rows: 3, blend: 0.5 }, held).unwrap();
    super::row("boundary-match-sheet", [matched.edges.len() as f64, seam.gap, seam.angle, seam.curvature]
        .into_iter().chain(control_net(&matched).unwrap().points.into_iter().flatten()));
    let mut rational = b.clone();
    rational.non_rat_to_rat();
    let mode = MatchRows { rows: 3, blend: 0.5 };
    let test = |s, t, m| match_boundary(s, Boundary::Left, t, Boundary::Left, MatchOrder::G2, m).is_err();
    let point = panel(&[(0., 0.), (-10., 0.)], &[0., 0.], &[0., 0.], vec![2., 2., 7., 7.], 1);
    super::row("boundary-match-refusals", [
        test(&rational, &arc, mode), test(&b, &point, mode), test(&b, &arc, MatchRows { rows: 2, blend: 0. }),
        test(&b, &arc, MatchRows { rows: 3, blend: -0.5 }),
        match_edge(&source, source.edges.len(), &other, other_edge, MatchOrder::G2, mode, held).is_err(),
        match_edge(&source, edge, &other, other_edge, MatchOrder::G2, mode, SeamBounds { gap: -1., ..held }).is_err(),
    ].map(|yes| if yes { 1. } else { 0. }));
}

fn flat(z: f64) -> NurbSurface {
    let rows = [0., 10.].iter().map(|&x| [0., 10.].iter().map(|&y| CPoint::from_point(Vec3::new(x, y, z))).collect()).collect();
    NurbSurface::new(rows, 1, 1, U.to_vec(), V.to_vec()).unwrap()
}

fn panel(across: &[(f64, f64)], y: &[f64], rise: &[f64], knots: Vec<f64>, degree: usize) -> NurbSurface {
    let rows = across.iter().map(|&(x, z)| y.iter().zip(rise).map(|(&y, &r)| CPoint::from_point(Vec3::new(x, y, z+r))).collect()).collect();
    let mut u = vec![-2.; across.len()];
    u.extend(vec![3.; across.len()]);
    NurbSurface::new(rows, across.len()-1, degree, u, knots).unwrap()
}

fn sheet(spline: NurbSurface) -> Brep {
    let (body, _) = sheet_on(&mut Kernel::default(), Surface::from(BSplineSurface::from_nurb(spline, false)), 1e-7).unwrap();
    Body::from_kernel(body).to_record().unwrap().0
}

fn minimum_u(sheet: &Brep, u: f64) -> usize {
    let Loop::Edges { edges } = &sheet.faces[0].loops[0] else { panic!("expected an edge loop") };
    edges.iter().find(|edge| matches!(&edge.pcurve, Curve2::Spline { points, .. }
        if points.iter().all(|p| p[0] == u))).unwrap().edge as usize
}
