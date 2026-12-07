use solidcore::{
    Kernel,
    geom::tol::USE_DEFAULT,
    nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as NurbSurface},
    surface::surface::{Surface, SurfaceKind},
    topology::brep::{p3::new_brep, sheet::{face_on, one_surface, sheet_of}},
};
use solidcore_ops::body::{Body, make_sphere, make_torus};
use solidcore_record::brep::Surface as RecordSurface;

const TOL: f64 = 1e-7;

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let crease = spline(&[(0., 0.), (5., 0.), (5., 5.)], &[0., 0., 0.5, 1., 1.]);
    let flat = spline(&[(0., 0.), (8., 4.)], &[0., 0., 1., 1.]);
    for (name, source, uc, vc) in [
        ("crease", &crease, &[0.25, 0.75][..], &[0.5][..]),
        ("flat", &flat, &[0.25, 0.5, 0.75][..], &[0.25, 0.75][..]),
    ] {
        let (body, faces) = sheet_of(&mut kernel, form(source), uc, vc, TOL).unwrap();
        let patches = one_surface(&kernel, &body).unwrap().unwrap();
        let SurfaceKind::BSpline(joined) = patches.surface.kind() else { panic!("expected spline") };
        let net = joined.gw_nurb().unwrap();
        super::row(&format!("sheet-grid-{name}-net"), [net.p() as f64, net.q() as f64,
            net.u_knots().len() as f64, net.v_knots().len() as f64].into_iter()
            .chain(net.u_knots().iter().copied()).chain(net.v_knots().iter().copied())
            .chain(net.rows().flatten().flat_map(|p| [p.x, p.y, p.z])));
        assert_eq!(faces.iter().map(|(id, _)| id).collect::<Vec<_>>(),
            patches.faces.iter().map(|(id, _)| id).collect::<Vec<_>>());
        super::row(&format!("sheet-grid-{name}-boxes"), patches.faces.iter().flat_map(|(_, b)|
            [b.min().x, b.min().y, b.max().x, b.max().y]));
        topology(&format!("sheet-grid-{name}-topology"), body);
    }

    for (name, primitive) in [
        ("sphere", make_sphere([0.; 3], 5.).unwrap()),
        ("torus", make_torus([0.; 3], 10., 3.).unwrap()),
    ] {
        let record = primitive.to_record().unwrap().0;
        let RecordSurface::RationalSpline { u_knots, v_knots, homogeneous } =
            record.faces[0].nurbs.as_ref().unwrap() else { panic!("expected analytic spline form") };
        let p = u_knots.len() - homogeneous.len() - 1;
        let q = v_knots.len() - homogeneous[0].len() - 1;
        let net = homogeneous.iter().map(|row| row.iter().map(|&[x,y,z,w]| CPoint::new(x,y,z,w)).collect()).collect();
        let spline = NurbSurface::new(net, p, q, u_knots.clone(), v_knots.clone()).unwrap();
        let (body, _) = sheet_of(&mut kernel, form(&spline), &[0.5], &[0.5], TOL).unwrap();
        let joined = one_surface(&kernel, &body).unwrap().is_some();
        super::row(&format!("sheet-grid-{name}-joined"), [flag(joined)]);
        topology(&format!("sheet-grid-{name}-topology"), body);
    }

    let left = spline(&[(0., 0.), (5., 0.)], &[0., 0., 0.5, 0.5]);
    let lifted = spline(&[(5., 1.), (5., 6.)], &[0.5, 0.5, 1., 1.]);
    let mut body = new_brep(&mut kernel, USE_DEFAULT, USE_DEFAULT).unwrap();
    for s in [&left, &lifted] {
        let surface = form(s);
        let bounds = surface.natural_uv_domain_with_nurb(&kernel).unwrap();
        face_on(&mut kernel, &mut body, surface, &bounds).unwrap();
    }
    body.refresh_cached_topology();
    super::row("sheet-grid-refusals", [
        flag(one_surface(&kernel, &body).unwrap().is_none()),
        flag(sheet_of(&mut kernel, form(&flat), &[0.75, 0.25], &[], TOL).is_err()),
        flag(sheet_of(&mut kernel, form(&flat), &[], &[0.], TOL).is_err()),
        flag(sheet_of(&mut kernel, form(&flat), &[], &[0.5, 0.5], TOL).is_err()),
    ]);
}

fn spline(rows: &[(f64, f64)], u: &[f64]) -> NurbSurface {
    let points = rows.iter().map(|&(x, z)| vec![CPoint::new(x, 0., z, NOW), CPoint::new(x, 4., z, NOW)]).collect();
    NurbSurface::new(points, 1, 1, u.to_vec(), vec![0.,0.,1.,1.]).unwrap()
}

fn form(s: &NurbSurface) -> Surface { Surface::from(BSplineSurface::from_gw_nurb(s)) }

fn topology(name: &str, body: solidcore::Brep) {
    let record = Body::from_kernel(body).to_record().unwrap().0;
    let open = record.edges.iter().filter(|edge| edge.uses.len()==1).count();
    let shared = record.edges.iter().filter(|edge| edge.uses.len()==2).count();
    super::row(name, [record.faces.len() as f64, record.edges.len() as f64, record.vertices.len() as f64,
        open as f64, shared as f64]);
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }
