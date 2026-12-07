use solidcore::{
    Kernel, Vec3,
    nurbs::{
        b_spline_surface::BSplineSurface, crv_basic::Boundary, math::CPoint, srf_basic::Surface as NurbSurface,
        srf_match::{MatchOrder, MatchRows, match_plane},
    },
    surface::surface::Surface,
    topology::brep::sheet::sheet_on,
};
use solidcore_ops::{
    body::Body,
    surface_cvs::{MirrorPlane, SeamBounds, control_net, match_plane as match_sheet},
};
use solidcore_record::brep::{Curve2, Loop};

const C: f64 = 9.396_926_207_859_085;
const S: f64 = 3.420_201_433_256_687;
const ACROSS: [f64; 4] = [2., 2., 8., 8.];
const ALONG: [f64; 4] = [-4., -4., 1., 1.];

fn deck(h: f64, fold: bool) -> NurbSurface {
    let p = |x, y, z| CPoint::from_point(Vec3::new(x, y, z));
    NurbSurface::new(
        vec![vec![p(0., h, 0.), p(20., h, 0.)], vec![p(0., C, S), p(20., if fold { -C } else { C }, S)]],
        1, 1, ACROSS.to_vec(), ALONG.to_vec(),
    ).unwrap()
}

pub(super) fn run() {
    let plane = Vec3::new(0., 2., 0.);
    let origin = Vec3::new(0., 0., 0.);
    let source = deck(0.25, false);
    let mut reverse_swap = deck(0.25, false);
    *reverse_swap.cpt_mut(0, 0).unwrap() = source.cpt(1, 0).unwrap();
    *reverse_swap.cpt_mut(0, 1).unwrap() = source.cpt(1, 1).unwrap();
    *reverse_swap.cpt_mut(1, 0).unwrap() = source.cpt(0, 0).unwrap();
    *reverse_swap.cpt_mut(1, 1).unwrap() = source.cpt(0, 1).unwrap();
    reverse_swap.swap_uv();
    for (name, s, side, order, count, blend) in [
        ("position", &source, Boundary::Left, MatchOrder::G0, 3, 0.5),
        ("tangent", &source, Boundary::Left, MatchOrder::G1, 2, 0.5),
        ("curvature", &source, Boundary::Left, MatchOrder::G2, 3, 0.5),
        ("reversed-maximum-v", &reverse_swap, Boundary::Top, MatchOrder::G2, 2, 0.),
    ] {
        let res = match_plane(s, side, origin, plane, order, MatchRows { rows: count, blend }).unwrap();
        let before = res.before;
        let after = res.after;
        super::row(&format!("mirror-match-{name}-measure"), [
            before.gap, before.angle, before.curvature, after.gap, after.angle, after.curvature,
            res.moved[0], res.moved[1], res.moved[2],
        ]);
        let surface = res.surface;
        super::row(&format!("mirror-match-{name}-net"),
            [surface.p() as f64, surface.q() as f64, surface.u_knots().len() as f64, surface.v_knots().len() as f64].into_iter()
                .chain(surface.u_knots().iter().copied()).chain(surface.v_knots().iter().copied())
                .chain(surface.rows().flatten().flat_map(|p| [p.x, p.y, p.z])));
    }
    let (shape, _) = sheet_on(&mut Kernel::default(), Surface::from(BSplineSurface::from_nurb(source.clone(), false)), 1e-7).unwrap();
    let sheet = Body::from_kernel(shape).to_record().unwrap().0;
    let Loop::Edges { edges } = &sheet.faces[0].loops[0] else { panic!("edge loop") };
    let id = edges.iter().find(|trim| matches!(&trim.pcurve, Curve2::Spline { points, .. }
        if points.iter().all(|uv| uv[0] == ACROSS[0]))).unwrap().edge as usize;
    let (after, measure) = match_sheet(&sheet, id, MirrorPlane { origin: [0.; 3], normal: [0., 1., 0.] },
        MatchOrder::G1, MatchRows { rows: 2, blend: 0.5 },
        SeamBounds { gap: 1e-9, angle: 1e-9, curvature: 1e-9 }).unwrap();
    let net = control_net(&after).unwrap();
    super::row("mirror-match-sheet", [after.edges.len() as f64, measure.gap, measure.angle, measure.curvature]
        .into_iter().chain(net.points.into_iter().flatten()));

    let check = |s, normal, rows, blend| match_plane(s, Boundary::Left, origin, normal, MatchOrder::G1,
        MatchRows { rows, blend }).is_err();
    let mut rational = source.clone();
    rational.non_rat_to_rat();
    super::row("mirror-match-refusals", [
        check(&source, origin, 2, 0.),
        check(&source, plane, 1, 0.),
        check(&source, plane, 2, 1.1),
        check(&deck(0., true), plane, 2, 0.),
        check(&rational, plane, 2, 0.),
    ].map(|flag| if flag { 1. } else { 0. }));
}
