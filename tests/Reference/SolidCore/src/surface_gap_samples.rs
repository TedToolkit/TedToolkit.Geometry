use solidcore::{
    Kernel, Point3,
    curve::{crv_on_surf::CrvOnSurf, curve::Curve},
    geom::{extent1d::Extent1d, extent2d::Extent2d},
    heal::gap::{Gap, GapFunction, GapSample},
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, b_spline_surface_n_lib::p2::OrientType,
        crv_basic, math::{CPoint, NOW}, srf_basic},
    primitive::api_curves::create_line_segment,
    surface::surface::Surface,
};

pub(super) fn capture(k: &mut Kernel) {
    let (mut body, face) = super::rectangle(k, 1);
    let front = super::bottom(k, &body, face, OrientType::Same);
    let back = super::bottom(k, &body, face, OrientType::Opposite);
    let edge = body.edgeuse(front).unwrap().edge.unwrap();
    let plane = body.face(face).unwrap().surface.as_ref().unwrap().clone();
    let knots = vec![10., 10., 11., 12., 13., 14., 15., 16., 16.];
    let points = [0., 0., 0., 0., 0., 10., 0.].map(|z| CPoint::new(1., 1., z, NOW));
    let peak = spline_curve(points.to_vec(), knots, 3);
    let trimmed = Extent1d::from_min_max(14.25, 15.8);
    emit(k, "trimmed-peak", GapFunction::crv_srf(2e-5, &peak, &trimmed, &plane, 20), None);
    emit(k, "stop-early", GapFunction::crv_srf(5., &peak, &trimmed, &plane, 8), Some(5.));
    body.edge_mut(edge).unwrap().interval = trimmed;
    body.edge_mut(edge).unwrap().curve = Some(peak);
    for (name, use_) in [("front", front), ("back", back)] {
        let gap = super::eu::calc_max_edge_face_gap(k, &mut body, use_, false).unwrap();
        let (first, second) = Gap::from(gap).gap_end_points(k, &mut body).unwrap();
        super::super::super::row(&format!("edge-face-gap-{name}"), [gap.gap_3d, gap.edge_t, gap.face_uv.x, gap.face_uv.y,
            first.x, first.y, first.z, second.x, second.y, second.z]);
    }

    let flat = grid(&[0., 4.], &[0., 3.], |_, _| 0.);
    let boundary = Curve::from(create_line_segment(Point3::new(-0.25, 1., 0.1), Point3::new(-1., 1., 0.25)).unwrap());
    emit(k, "boundary", GapFunction::crv_srf(2e-5, &boundary, &boundary.natural_interval(), &flat, 6), None);
    let trace_uv = spline_curve(vec![CPoint::new(0.31, 1.3, 0., NOW), CPoint::new(3.42, 2.1, 0., NOW)],
        vec![0., 0., 1., 1.], 2);
    let trace = Curve::from(CrvOnSurf::new(k, trace_uv, flat.clone(), Some(Extent2d::from_bounds(0., 0., 4., 3.)), 3).unwrap());
    emit(k, "own-surface", GapFunction::crv_srf(2e-5, &trace, &trace.natural_interval(), &flat, 5), None);

    // WR-89's trimmed two-axis grid, with a unique peak for the surface-to-surface scan.
    let patch = grid(&[0., 1., 3., 4.], &[0., 1., 2., 3.], |u, v| {
        if u == 3. && v == 1. { 8. } else { u * 0.1 + v * 0.01 }
    });
    let trimmed = Extent2d::from_bounds(0.5, 0.25, 3.5, 2.75);
    emit(k, "spline-grid", GapFunction::srf_srf(2e-5, &patch, &trimmed, &plane, 3, 4), None);
    emit(k, "spline-grid-stop", GapFunction::srf_srf(2., &patch, &trimmed, &plane, 3, 4), Some(2.));
    emit(k, "plane-grid", GapFunction::srf_srf(2e-5, &plane, &trimmed, &plane, 4, 4), None);
}

fn spline_curve(points: Vec<CPoint>, knots: Vec<f64>, dimension: u64) -> Curve {
    Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(points, 1, knots).unwrap(), dimension, false))
}

fn grid(us: &[f64], vs: &[f64], height: impl Fn(f64, f64) -> f64) -> Surface {
    let points = us.iter().map(|&u| vs.iter().map(|&v| CPoint::new(u, v, height(u, v), NOW)).collect()).collect();
    let knots = |axis: &[f64]| [vec![axis[0]], axis.to_vec(), vec![axis[axis.len() - 1]]].concat();
    let net = srf_basic::Surface::new(points, 1, 1, knots(us), knots(vs)).unwrap();
    Surface::from(BSplineSurface::from_nurb(net, false))
}

fn emit(k: &Kernel, name: &str, mut function: GapFunction<'_>, stop: Option<f64>) {
    let max = *function.max_gap_sample(k, stop.is_some()).unwrap();
    let samples = function.samples();
    let min = samples[function.min_sample_index()];
    let stopped = stop.and_then(|limit| samples.iter().position(|sample| sample.length() > limit));
    let count = stopped.map_or(samples.len(), |i| i + 1);
    let summary = [count as f64, u8::from(function.all_normal_gaps().unwrap()) as f64, u8::from(stopped.is_some()) as f64];
    super::super::super::row(&format!("surface-gap-{name}"), summary.into_iter().chain(witness(min)).chain(witness(max)));

    fn witness(sample: GapSample) -> [f64; 12] {
        let (from, to) = (sample.this_pos(), sample.other_pos());
        let (p, q) = (sample.this_param(), sample.other_param());
        [sample.length(), p.x, p.y, from.x, from.y, from.z, q.x, q.y, to.x, to.y, to.z, sample.drop_type().code() as f64]
    }
}
