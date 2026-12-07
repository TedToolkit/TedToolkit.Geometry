use solidcore::{
    Brep, Kernel, Point3,
    blend::{
        fillet_corner::p3::{CornerFilletBrep, CornerPatchEnv, FilletCorner, FilletCornerKind, IndexedSolvers},
        fillet_geom::p1::{FilletBrep, FilletEdgeType},
    },
    curve::curve::Curve,
    geom::{extent1d::Extent1d, tol::USE_DEFAULT},
    nurbs::{
        b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface,
        b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType},
        crv_basic::Curve as Net, math::{CPoint, NOW},
    },
    surface::surface::Surface,
    topology::{brep::{p2::ArenaNotifyState, p3::new_brep}, edge},
};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut kernel = Kernel::default();
    let vertices = [(0.12, 0.1), (0.77, 0.19), (0.9, 0.48), (0.68, 0.79), (0.24, 0.75)];
    let line = |dim, a: (f64, f64), b: (f64, f64)| BSplineCurve::create_line_segment(dim,
        Point3::new(a.0, a.1, 0.), Point3::new(b.0, b.1, 0.));
    let a = vertices[0];
    let b = vertices[1];
    let eased: Vec<_> = (0..6).map(|i| CPoint::new(a.0 + (b.0 - a.0) * (i as f64 / 5.),
        if i < 3 { a.1 } else { b.1 }, 0., NOW)).collect();
    let quintic = |dim| -> Result<BSplineCurve, Box<dyn std::error::Error>> {
        let knots = [[0.; 6], [1.; 6]].concat();
        Ok(BSplineCurve::from_nurb(Net::new(eased.clone(), 5, knots)?, dim, false))
    };
    let mut spatial = vec![quintic(3)?];
    let mut parameters = vec![Some(quintic(2)?)];
    for i in 1..5 {
        let (first, last) = (vertices[i], vertices[(i + 1) % 5]);
        spatial.push(line(3, first, last)?);
        parameters.push(Some(line(2, first, last)?));
    }
    let plane = Surface::from(BSplineSurface::create_bilinear_surface(Point3::ZERO,
        Point3::new(1., 0., 0.), Point3::new(0., 1., 0.), Point3::new(1., 1., 0.))?);
    let neighbours = [Some(BlendNeighbour { surface: &plane }); 5];
    let patches = BSplineSurface::create_corner_blend(&kernel, &spatial, &[OrientType::Same; 5],
        &parameters, &neighbours, 1e-6, 0.007, false)?;

    let guide_domain = Extent1d::from_min_max(-2., 4.);
    let mut original = spatial[0].clone();
    original.edit_parameterization(&guide_domain)?;
    let guide = Curve::from(original);
    let ends: Vec<_> = [-2., 1., 4.].into_iter().map(|t| guide.evaluate_point(&kernel, t)).collect::<Result<_, _>>()?;
    for (name, ease) in [("ordinary", 0.), ("retained", 2.)] {
        let mut pseudo = FilletBrep::new();
        let first = pseudo.brep_mut().add_vertex(ends[0])?;
        let last = pseudo.brep_mut().add_vertex(ends[2])?;
        let id = pseudo.new_fillet_edge(first, last, None)?;
        pseudo.fillet_edge_mut(id)?.set_fillet_edge_type(FilletEdgeType::RailRailInterpolation);
        pseudo.brep_mut().edge_mut(id)?.curve = Some(guide.clone());
        pseudo.brep_mut().edge_mut(id)?.interval = guide_domain;

        let mut corner = FilletCorner::new(FilletCornerKind::ConvexNByN, None, None, None, 1e-6, 0.007);
        corner.ease_dist = ease;
        corner.edges.push(id);
        corner.surfaces = patches.iter().cloned().map(Surface::from).collect();
        let target = new_brep(&mut kernel, USE_DEFAULT, USE_DEFAULT)?;
        let mut output = new_brep(&mut kernel, USE_DEFAULT, USE_DEFAULT)?;
        let mut notify = ArenaNotifyState::new(&output);
        {
            let mut fillet = CornerFilletBrep { brep: &mut output, notify: notify.env(None) };
            corner.make_face_brep_with(&mut CornerPatchEnv {
                k: &mut kernel, target: &target, pseudo: &mut pseudo, solvers: &IndexedSolvers(&[]),
                fillet: Some(&mut fillet), note_face_error: &mut |_| {},
            })?;
        }
        observe(&kernel, &output, &format!("{name}-first"), ends[0], ends[1])?;
        observe(&kernel, &output, &format!("{name}-second"), ends[1], ends[2])?;
    }
    Ok(())
}

fn observe(k: &Kernel, body: &Brep, name: &str, start: Point3, end: Point3) -> Result<(), Box<dyn std::error::Error>> {
    for &id in body.edge_list() {
        let Some(curve) = edge::curve(body, id)? else { continue; };
        let range = edge::interval(body, id)?;
        let a = curve.evaluate_point(k, range.min())?;
        let b = curve.evaluate_point(k, range.max())?;
        let same = a.distance(start) < 1e-7 && b.distance(end) < 1e-7;
        let reverse = b.distance(start) < 1e-7 && a.distance(end) < 1e-7;
        if !(same || reverse) { continue; }
        let (knots, _) = curve.knots(k, None)?;
        print!("{name}\t{}\t{}\t{:.17e}\t{:.17e}", curve.degree()?, knots.len() - 1, range.min(), range.max());
        for s in [0., 0.25, 0.5, 0.75, 1.] {
            let t = range.evaluate(if same { s } else { 1. - s });
            let point = curve.evaluate_point(k, t)?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
        }
        println!();
        return Ok(());
    }
    Err(format!("no edge matches {name}").into())
}
