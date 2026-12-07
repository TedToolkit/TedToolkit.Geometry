use solidcore::{Kernel, Vec3};
use solidcore::curve::{crv_in_volume::CrvInVolume, curve::Curve, hermite_curve::HermiteCurve};
use solidcore::geom::vector2d::Vec2;
use solidcore::nurbs::{b_spline_surface::BSplineSurface, b_spline_surface_n_lib::p2::EvaluateFlags,
    math::{CPoint, NOW}, srf_basic};
use solidcore::surface::{
    bend_volume::BendVolume, srf_in_volume::SrfInVolume, surface::Surface,
    twist_volume::TwistVolume, unbend_volume::UnbendVolume, volume::{EvalOptions, Volume},
};

pub(super) fn run() {
    let kernel = Kernel::default();
    let options = EvalOptions::default();
    let point = Vec3::new(2., 1., 1.2);
    let chain = make_chain();
    let eval = chain.evaluate(point, 3, &options).unwrap();
    super::row("volume-chain-parameters", pack(&eval));
    let mapped = chain.map(chain.orient_point(point).unwrap(), 3, &options).unwrap();
    super::row("volume-chain-model", pack(&mapped));
    let inverse = chain.inv_evaluate_point(&kernel, eval[0], Some(point), None, true).unwrap();
    super::row("volume-chain-inverse", inverse.points.into_iter().flat_map(coords));

    let mut seam = TwistVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 10., 1e-4);
    seam.add_next_map(BendVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 2.7, 1e-4), 2).unwrap();
    let seam_point = Vec3::new(2.5, 2.7 * std::f64::consts::PI, 0.);
    let seam_target = seam.evaluate(seam_point, 0, &options).unwrap()[0];
    let mut inverse = seam.inv_evaluate_point(&kernel, seam_target, None, None, true).unwrap().points;
    inverse.sort_by(|a, b| a.y.total_cmp(&b.y));
    super::row("volume-chain-seam", inverse.into_iter().flat_map(coords));

    for (case, param_space, t) in [("parameters", true, 0.35), ("model", false, 0.75), ("end", false, 1.)] {
        let source = Curve::from(HermiteCurve::new(Vec3::new(1.5, 0.25, 0.3), Vec3::new(1.25, -0.2, 0.9),
            Vec3::new(2.6, 1.1, 1.2), Vec3::new(0.5, 1.3, 0.2), 3));
        let embedded = CrvInVolume::new(source, param_space, make_chain(), 0, 0).unwrap();
        let evaluated = embedded.evaluate(&kernel, t, 3, false, false).unwrap();
        super::row(&format!("volume-curve-{case}"), evaluated.into_iter().flat_map(coords));
    }

    for (case, param_space, rational, u, v) in [
        ("parameters", true, false, 3.1, 0.3), ("model", false, true, 3.6, -0.4),
        ("clamped", false, true, 5.7, -1.4),
    ] {
        let surface = SrfInVolume::new(&kernel, make_surface(rational), param_space, make_chain(), 0, 0).unwrap();
        let uv = Vec2::new(u, v);
        let result = surface.evaluate(&kernel, uv, 3, 3, EvaluateFlags {
            only_upper_half: true, non_zero_tangents: false, ..EvaluateFlags::default()
        }).unwrap();
        let normal = surface.evaluate_normal(&kernel, uv, solidcore::nurbs::knots::Side::Right,
            solidcore::nurbs::knots::Side::Right).unwrap();
        let mut packed = Vec::new();
        for i in 0..=3 {
            for j in 0..=3-i {
                packed.extend(coords(result[i][j]));
            }
        }
        packed.extend(coords(normal));
        super::row(&format!("volume-surface-{case}"), packed);
    }
}

pub(super) fn make_chain() -> Volume {
    let mut twist = TwistVolume::create(Vec3::new(3., -2., 1.5), Vec3::new(0., 0.6, 0.8), Vec3::X, 6., 1e-4);
    let mut bend = BendVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 2.7, 1e-4);
    let unbend = UnbendVolume::create(Vec3::new(0.2, -0.3, 0.4), Vec3::new(0.6, 0., 0.8), Vec3::Y, 3.2, 1e-4);
    bend.add_next_map(unbend, 2).unwrap();
    twist.add_next_map(bend, 2).unwrap();
    twist
}

fn make_surface(rational: bool) -> Surface {
    let rows = (0..3).map(|i| {
        (0..3).map(|j| {
            let (u, v) = (i as f64, j as f64);
            let point = Vec3::new(1.4 + 0.55 * u + 0.25 * v, -0.35 + 0.65 * v + 0.11 * u * v,
                0.2 * u * u + 0.17 * v * v + 0.09 * u * v);
            if rational {
                let w = 1. + 0.3 * u + 0.11 * v;
                CPoint::new(point.x * w, point.y * w, point.z * w, w)
            } else {
                CPoint::new(point.x, point.y, point.z, NOW)
            }
        }).collect()
    }).collect();
    let spline = srf_basic::Surface::new(rows, 2, 2, vec![2., 2., 2., 5., 5., 5.],
        vec![-1., -1., -1., 1.5, 1.5, 1.5]).unwrap();
    Surface::from(BSplineSurface::from_nurb(spline, false))
}

fn pack(jet: &[Vec3]) -> Vec<f64> {
    let mut values = Vec::new();
    for u in 0..=3 {
        for v in 0..=3-u {
            for w in 0..=3-u-v {
                values.extend(coords(jet[(u * 4 + v) * 4 + w]));
            }
        }
    }
    values
}

fn coords(point: Vec3) -> [f64; 3] {
    [point.x, point.y, point.z]
}
