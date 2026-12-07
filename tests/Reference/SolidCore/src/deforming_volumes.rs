use solidcore::Vec3;
use solidcore::surface::{
    bend_volume::BendVolume, twist_volume::TwistVolume, unbend_volume::UnbendVolume,
    volume::{EvalOptions, Volume, VolumeKind},
};

pub(super) fn run() {
    let tilted_origin = Vec3::new(3., -2., 1.5);
    let tilted_axis = Vec3::new(0., 0.6, 0.8);
    let radius = 2.5;
    let tolerance = 1e-4;
    for (name, origin, axis, period, point) in [
        ("twist", Vec3::ZERO, Vec3::Z, 7., Vec3::new(2., -0.75, 1.2)),
        ("twist-left", tilted_origin, tilted_axis, -7., Vec3::new(0.25, 2., -1.7)),
        ("twist-axis", Vec3::ZERO, Vec3::Z, 7., Vec3::new(0., 0., 4.)),
        ("bend", tilted_origin, tilted_axis, 0., Vec3::new(3.25, -1.75, 2.)),
        ("bend-seam", Vec3::ZERO, Vec3::Z, 0., Vec3::new(3.25, -radius * std::f64::consts::PI, 1.)),
        ("unbend", tilted_origin, tilted_axis, 0., Vec3::new(2.5, -1.75, 2.)),
        ("unbend-left", Vec3::ZERO, Vec3::Z, 0., Vec3::new(-2.5, 1.75, 2.)),
    ] {
        let volume = if name.starts_with("twist") {
            TwistVolume::create(origin, axis, Vec3::X, period, tolerance)
        } else if name.starts_with("bend") {
            BendVolume::create(origin, axis, Vec3::X, radius, tolerance)
        } else {
            UnbendVolume::create(origin, axis, Vec3::X, radius, tolerance)
        };
        evaluate(name, &volume, point);
    }

    let bend = BendVolume::from_members(radius, tolerance);
    let unbend = UnbendVolume::from_members(radius, tolerance);
    let status = [
        Vec3::new(-3., 0., 2.), Vec3::new(0.4 * tolerance, 0.4 * tolerance, 2.),
        Vec3::new(3., 0., 2.), Vec3::new(2., 8., 2.), Vec3::new(0.95 * tolerance, 0., 0.),
    ].into_iter().flat_map(|p| {
        let (_, [axis, seam, _]) = unbend.is_on_boundary_simple(p, None);
        [f64::from(bend.is_point_in_param_domain_simple(p)), f64::from(axis), f64::from(seam)]
    });
    super::row("volume-map-boundary", status);
    let (guesses, regular) = bend.inv_evaluate_guess_point_simple(Vec3::new(0., 0., 4.));
    super::row("volume-map-bend-axis-inverse", [f64::from(regular)].into_iter().chain(guesses.into_iter().flat_map(coords)));
}

fn evaluate(name: &str, volume: &Volume, point: Vec3) {
    let options = EvalOptions::default();
    let native = volume.evaluate(point, 3, &options).unwrap();
    let mut packed = Vec::new();
    for u in 0..=3 {
        for v in 0..=3-u {
            for w in 0..=3-u-v {
                packed.extend(coords(native[(u * 4 + v) * 4 + w]));
            }
        }
    }
    super::row(&format!("volume-map-{name}-jet"), packed);
    let mapped = volume.map(volume.orient_point(point).unwrap(), 0, &options).unwrap()[0];
    super::row(&format!("volume-map-{name}-world"), coords(mapped));

    let local = volume.evaluate_simple(point, 0, &options).unwrap()[0];
    let mut inverse = match volume.kind() {
        VolumeKind::Bend(bend) => bend.inv_evaluate_guess_point_simple(local).0,
        _ => volume.inv_evaluate_guess_point_simple(local).unwrap(),
    };
    inverse.sort_by(|a, b| a.y.total_cmp(&b.y));
    super::row(&format!("volume-map-{name}-inverse"), inverse.into_iter().flat_map(coords));
    let domain = volume.natural_param_domain().unwrap();
    super::row(&format!("volume-map-{name}-domain"), [domain.min(), domain.max()].into_iter().flat_map(coords));
}

fn coords(point: Vec3) -> [f64; 3] {
    [point.x, point.y, point.z]
}
