use solidcore::{
    Kernel, Vec2, Vec3,
    nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as NlSurface},
    surface::surf_of_extrusion::SurfOfExtrusion,
};

pub(super) fn run() {
    let kernel = Kernel::default();
    for case in 0..8 {
        let rational = matches!(case, 1 | 4 | 6);
        let degree = if case == 5 { 1 } else { 2 };
        let mut net = Vec::new();
        for i in 0..=degree {
            let start = Vec3::new(i as f64, if i == 1 { 1. } else { 0. }, 3.);
            let mut translation = if case == 7 { Vec3::ZERO } else { Vec3::new(1., -2., 4.) };
            if case == 3 && i == 1 {
                translation.x += 0.1;
            }
            let weight = if rational && i == 1 { 1.5 } else { 1. };
            let end_weight = if case == 6 { 3. * weight } else if case == 4 && i == 1 { 0.8 } else { weight };
            net.push(vec![control(start, weight, rational), control(start + translation, end_weight, rational)]);
        }
        let mut profile_knots = vec![2.; degree + 1];
        profile_knots.extend(vec![5.; degree + 1]);
        let sweep_knots = vec![3., 3., 7., 7.];
        let (net, du, dv, ku, kv) = if case == 2 {
            let transposed = (0..2).map(|j| net.iter().map(|row| row[j]).collect()).collect();
            (transposed, 1, degree, sweep_knots, profile_knots)
        } else {
            (net, degree, 1, profile_knots, sweep_knots)
        };
        let source = BSplineSurface::from_nurb(NlSurface::new(net, du, dv, ku, kv).unwrap(), rational);
        let result = SurfOfExtrusion::is_nurb_surface_surf_of_extrusion(&kernel, &source, 1.)
            .unwrap_or_else(|err| panic!("extrusion recognition {case}: {err:?}"));
        let mut row = vec![f64::from(result.is_some())];
        if let Some(extrusion) = result {
            let v = extrusion.extrusion_vector();
            let domain = extrusion.step_uv_domain();
            row.extend([f64::from(extrusion.swap_uv()), v.x, v.y, v.z,
                domain.min().x, domain.min().y, domain.max().x, domain.max().y]);
            for fraction in [0., 0.37, 1.] {
                let t = if case == 6 { (3. * fraction) / (1. + 2. * fraction) } else { fraction };
                let p = extrusion.evaluate_step_point(&kernel, Vec2::new(2. + 3. * fraction, 3. + 4. * t)).unwrap();
                row.extend([p.x, p.y, p.z]);
            }
        }
        super::row(&format!("extrusion-recognition-{case}"), row);
    }
}

fn control(point: Vec3, weight: f64, rational: bool) -> CPoint {
    CPoint::new(point.x * weight, point.y * weight, point.z * weight, if rational { weight } else { NOW })
}
