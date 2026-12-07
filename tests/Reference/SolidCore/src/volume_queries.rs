use solidcore::{Kernel, Vec3};
use solidcore::geom::transform::Transform;
use solidcore::surface::{
    bend_volume::BendVolume, twist_volume::TwistVolume, unbend_volume::UnbendVolume,
    volume::{Volume, VolumeKind},
};

use super::volume_composition::make_chain;

pub(super) fn run() {
    let k = Kernel::default();
    let bend = || BendVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 2.5, 1e-4);
    let unbend = || UnbendVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 2.5, 1e-4);
    let twist = || TwistVolume::create(Vec3::new(3., -2., 1.5), Vec3::new(0., 0.6, 0.8), Vec3::X, 6., 1e-4);
    let unbend_segments = UnbendVolume::from_members(2.5, 1e-4);
    super::row("volume-domain-segments", [
        (Vec3::new(-1., -1., 0.), Vec3::new(-1., 1., 0.)),
        (Vec3::new(1., -1., 0.), Vec3::new(1., 1., 0.)),
        (Vec3::new(0., -1., 0.), Vec3::new(0., 1., 3.)),
        (Vec3::new(5e-5, 0., 0.), Vec3::new(5e-5, 0., 2.)),
        (Vec3::new(1., 1., 0.), Vec3::new(1., 1., 2.)),
        (Vec3::ZERO, Vec3::ZERO),
        (Vec3::new(1., 0., 0.), Vec3::new(2., 0., 0.)),
        (Vec3::new(-1., -1., 0.), Vec3::new(-1., 0., 1.)),
    ].into_iter().map(|(a, b)| f64::from(unbend_segments.is_line_in_param_domain_simple(a, b))));

    let placed_bend = BendVolume::create(Vec3::new(3., -2., 1.5), Vec3::new(0., 0.6, 0.8), Vec3::X, 2.5, 1e-4);
    super::row("volume-domain-points", [Vec3::new(2., 4., 1.), Vec3::new(2., 8., 1.), Vec3::ZERO]
        .into_iter().flat_map(|p| {
            let world = placed_bend.orient_point(p).unwrap();
            [f64::from(placed_bend.is_point_in_param_domain(p, true).unwrap()),
                f64::from(placed_bend.is_point_in_in_space_domain(world, true).unwrap().0)]
        }));

    let mut chain = TwistVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 6., 1e-4);
    chain.add_next_map(bend(), 2).unwrap();
    super::row("volume-domain-chain", [Vec3::new(2., 1., 0.), Vec3::new(2., 8., 0.), Vec3::new(2., 16., 0.)]
        .into_iter().map(|p| f64::from(chain.is_point_in_param_domain(p, true).unwrap())));

    let map = bend();
    let seam = std::f64::consts::PI * 2.5;
    let seam_target = map.evaluate_point(Vec3::new(2., seam, 1.), true).unwrap();
    write_inverse(&k, "bend-seam", &map, seam_target, None, false);
    write_inverse(&k, "bend-preferred", &map, seam_target, Some(Vec3::new(2., -seam, 1.)), false);

    let map = twist();
    let twist_target = map.evaluate_point(Vec3::new(2., 1., 1.2), true).unwrap();
    write_inverse(&k, "twist", &map, twist_target, None, false);
    let map = Volume::new(VolumeKind::Transform(Transform::new(Vec3::new(2., -1., 0.5),
        Vec3::new(1.5, 0.2, -0.1), Vec3::new(0.45, 2., 0.25), Some(Vec3::new(0.1, 0., 0.75)))));
    let affine_target = map.evaluate_point(Vec3::new(1.5, -2., 0.6), true).unwrap();
    write_inverse(&k, "affine", &map, affine_target, None, false);
    let map = make_chain();
    let chain_target = map.evaluate_point(Vec3::new(2., 1., 1.2), true).unwrap();
    write_inverse(&k, "chain", &map, chain_target, None, false);
    write_inverse(&k, "chain-model", &map, chain_target, None, true);
    write_inverse(&k, "unbend-outside", &unbend(), Vec3::new(2., -8.6, 1.), None, false);
}

fn write_inverse(k: &Kernel, name: &str, volume: &Volume, point: Vec3, guess: Option<Vec3>, model: bool) {
    let result = if model {
        volume.inv_map_point(k, point, guess, None, true)
    } else {
        volume.inv_evaluate_point(k, point, guess, None, true)
    }.unwrap();
    let mut solutions: Vec<_> = result.points.into_iter().zip(result.gaps).collect();
    solutions.sort_by(|a, b| a.0.y.total_cmp(&b.0.y));
    super::row(&format!("volume-inverse-{name}"), [point.x, point.y, point.z].into_iter()
        .chain(solutions.into_iter().flat_map(|(p, gap)| [p.x, p.y, p.z, gap])));
}
