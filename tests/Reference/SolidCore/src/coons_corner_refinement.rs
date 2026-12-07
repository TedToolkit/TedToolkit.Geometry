use solidcore::{
    Kernel,
    curve::curve::Curve,
    geom::tol::USE_DEFAULT,
    math::{Point2, Point3},
    nurbs::{
        b_spline_curve::BSplineCurve,
        b_spline_surface::BSplineSurface,
        b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType},
        math::{CPoint, NOW},
        srf_basic::Surface as SurfaceNet,
    },
    query::{continuity::seam_normal_angle, seam_bound::seam_angle_lower_bound},
    surface::surface::Surface,
    topology::{
        brep::{p2::ArenaNotifyState, p3::new_brep, p7::{FaceCurvesInput, make_face_with_curves}},
        brep_cache::{CacheObject, arena_identity},
    },
};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut kernel = Kernel::default();
    let line = |dim, ax, ay, bx, by| BSplineCurve::create_line_segment(dim,
        Point3::new(ax, ay, 0.), Point3::new(bx, by, 0.));
    let edges = [line(3, 0., 0., 0., 1.)?, line(3, 0., 0., 1., 0.)?,
        line(3, 1., 0., 1., 1.)?, line(3, 0., 1., 1., 1.)?];
    let uv = [Some(line(2, 0., 0., 0., 1.)?), Some(line(2, 0., 0.5, 1., 0.5)?),
        Some(line(2, 1., 0., 1., 1.)?), Some(line(2, 0., 0.5, 1., 0.5)?)];
    let orientations = [OrientType::Opposite, OrientType::Same, OrientType::Same, OrientType::Opposite];
    for (case, amplitude) in [("curved", 0.01), ("graded", 0.04), ("flat", 0.)] {
        let limit = 0.004;
        let supports = [support(0.5, 0.)?, support(0., amplitude)?, support(0.5, 0.)?, support(1., amplitude)?];
        let neighbours = supports.each_ref().map(|surface| Some(BlendNeighbour { surface }));
        for (kind, flags) in [("ordinary", 0), ("face-sided", 5)] {
            let patches = BSplineSurface::create_corner_blend_on_faces(&kernel, &edges, &orientations, &uv,
                &neighbours, 1e-6, limit, false, flags)?;
            let [patch] = patches.as_slice() else { return Err("expected one corner patch".into()) };
            let net = patch.control_point_net()?;
            let surface = Surface::from(patch.clone());
            let mut values = vec![amplitude, limit, net.u_count as f64, net.v_count as f64];
            for i in 0..4 {
                let edge = &edges[i];
                let angle = seam_normal_angle(&kernel, &Curve::from(edge.clone()), edge.natural_interval(),
                    [(&surface, 1.), (&supports[i], 1.)])?.ok_or("expected a sampled seam angle")?;
                let lower = seam_angle_lower_bound(&kernel, edge, edge.natural_interval(), [&surface, &supports[i]])?
                    .ok_or("expected a proved seam lower bound")?;
                values.extend([angle, lower]);
            }
            for (u, v) in [(0.25, 0.25), (0.125, 0.875), (0.5, 0.25), (0.82, 0.73)] {
                let point = patch.evaluate_simple(Point2::new(u, v), 0, 0, true, true, false)?[0][0];
                values.extend([point.x, point.y, point.z]);
            }
            let mut body = new_brep(&mut kernel, USE_DEFAULT, USE_DEFAULT)?;
            let mut state = ArenaNotifyState::new(&body);
            let region = body.infinite_region();
            let input = FaceCurvesInput {
                loops: vec![4],
                curves_3d: Some([1, 2, 3, 0].into_iter().map(|i| Some(Curve::from(edges[i].clone()))).collect()),
                uv_curves: None,
                orientations: vec![OrientType::Same, OrientType::Same, OrientType::Opposite, OrientType::Opposite],
                loop_points: vec![],
            };
            let domain = patch.natural_uv_domain();
            let _face = make_face_with_curves(&mut kernel, &mut body, region, input, surface, &domain, OrientType::Same, None,
                &|f| arena_identity(CacheObject::Face(f)), &mut state.env(None))?.face.ok_or("expected a corner face")?;
            values.extend([body.face_list().len() as f64, body.edge_list().len() as f64, body.vertex_list().len() as f64]);
            print!("{case}-{kind}");
            for value in values {
                print!("\t{value:.17e}");
            }
            println!();
        }
    }
    Ok(())
}

fn support(center: f64, amplitude: f64) -> Result<Surface, Box<dyn std::error::Error>> {
    let points = [0., 0.5, 1.].into_iter().map(|x| [-0.5, 0.5].into_iter().map(|dy| {
        let z = if x == 0.5 { dy * amplitude / 2. } else { 0. };
        CPoint::new(x, center + dy, z, NOW)
    }).collect()).collect();
    let net = SurfaceNet::new(points, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?;
    Ok(Surface::from(BSplineSurface::from_nurb(net, false)))
}
