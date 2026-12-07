use solidcore::{geom::extent3d::Extent3d, math::Vec3};

fn main() {
    let extent = Extent3d::from_points(Vec3::new(-1., 0., 2.), Vec3::new(3., 5., 4.));
    for (name, origin, direction) in [
        ("axis", Vec3::ZERO, Vec3::Z),
        ("slanted", Vec3::ZERO, Vec3::new(0.6, 0., -0.8)),
        ("reversed", Vec3::new(1., 1., 1.), -Vec3::X),
        ("scaled", Vec3::new(1., 1., 1.), Vec3::new(1., 2., 2.)),
        ("inside", Vec3::new(1., 3., 3.), Vec3::new(-2., 3., -1.)),
        ("zero-direction", Vec3::new(1., 1., 1.), Vec3::ZERO),
    ] {
        let [low, high] = extent.span_along(origin, direction);
        println!("{name}\t{low:.17e}\t{high:.17e}");
    }
    for (name, origin, direction) in [
        ("plane-front", Vec3::ZERO, Vec3::Z),
        ("plane-back", Vec3::new(0., 0., 6.), Vec3::Z),
        ("plane-touching", Vec3::new(0., 0., 2.), Vec3::Z),
        ("plane-crossing", Vec3::new(0., 0., 3.), Vec3::Z),
        ("plane-slanted", Vec3::new(0., 0., -5.), Vec3::new(0.6, 0., 0.8)),
        ("plane-reversed", Vec3::ZERO, -Vec3::Z),
    ] {
        let d = extent.distance_to_plane(origin, direction);
        println!("{name}\t{d:.17e}");
    }
    let tiny = Extent3d::from_points(Vec3::new(0., 0., 1e-200), Vec3::new(1., 1., 2e-200));
    println!("plane-tiny\t{:.17e}", tiny.distance_to_plane(Vec3::ZERO, Vec3::Z));
}
