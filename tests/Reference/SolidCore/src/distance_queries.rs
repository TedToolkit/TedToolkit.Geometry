use solidcore::kernel::Kernel;
use solidcore::math::Vec3;
use solidcore::primitive::api_primitives::create_box;
use solidcore::query::api_queries::{box_max_distance_to_point, point_distance, vertex_distance};
use solidcore::query::api_queries::Distance;
use solidcore::Result;

fn main() -> Result<()> {
    for (name, a, b) in [
        ("pythagorean", Vec3::ZERO, Vec3::new(3., 4., 12.)),
        ("diagonal", Vec3::new(1., 2., 3.), Vec3::new(2., 3., 4.)),
        ("rounded-difference", Vec3::new(9_007_199_254_740_992., 0., 0.), Vec3::new(-1., 0., 0.)),
        ("tiny", Vec3::ZERO, Vec3::new(1e-200, 0., 0.)),
        ("coincident", Vec3::new(1e200, 0., 0.), Vec3::new(1e200, 0., 0.)),
        ("nonfinite", Vec3::ZERO, Vec3::new(f64::NAN, 0., 0.)),
        ("point-overflow", Vec3::ZERO, Vec3::new(1e200, 0., 0.)),
    ] {
        emit_distance(name, point_distance(a, b));
    }
    let mut k = Kernel::default();
    let body = create_box(&mut k, Vec3::ZERO, 1., 2., 3.)?;
    let vertex = body.vertices().iter().find(|(_, v)| v.point == Vec3::ZERO).unwrap().0;
    emit_distance("vertex", vertex_distance(&body, vertex, Vec3::new(3., 4., 12.)));

    for (name, a, b, p) in [
        ("box-inner", Vec3::ZERO, Vec3::new(4., 5., 6.), Vec3::new(2., 1., 2.)),
        ("box-outer", Vec3::new(4., 5., 6.), Vec3::ZERO, Vec3::new(5., 1., 2.)),
        ("box-point", Vec3::new(1., 1., 1.), Vec3::new(1., 1., 1.), Vec3::new(4., 5., 13.)),
        ("box-nonfinite", Vec3::ZERO, Vec3::X, Vec3::new(f64::INFINITY, 0., 0.)),
        ("box-overflow", Vec3::ZERO, Vec3::new(1e200, 0., 0.), Vec3::ZERO),
    ] {
        match box_max_distance_to_point(a, b, p) {
            Ok(d) if d.is_infinite() => println!("{name}\t2\t0"),
            Ok(d) => println!("{name}\t1\t{d:.17e}"),
            Err(_) => println!("{name}\t0\t0"),
        }
    }
    Ok(())
}

fn emit_distance(name: &str, distance: Result<Distance>) {
    match distance {
        Ok(d) => println!("{name}\t1\t{:.17e}\t{:.17e}", d.value, d.bound),
        Err(_) => println!("{name}\t0\t0\t0"),
    }
}
