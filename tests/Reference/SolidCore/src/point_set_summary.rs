use solidcore::{math::Vec2, query::api_queries::point_set_summary};

fn main() {
    for (name, points) in [
        ("symmetric", vec![Vec2::new(-2., 0.), Vec2::new(2., 0.), Vec2::new(0., -1.), Vec2::new(0., 1.)]),
        ("triangle", vec![Vec2::ZERO, Vec2::new(6., 0.), Vec2::new(0., 3.)]),
        ("translated", vec![Vec2::new(1e12 - 3., -1e12), Vec2::new(1e12 + 3., -1e12)]),
        ("single", vec![Vec2::new(-7., 11.)]),
        ("repeated", vec![Vec2::new(-2., 3.); 4]),
        ("subnormal-distance", vec![Vec2::new(1e-200, 0.), Vec2::new(-1e-200, 0.)]),
        ("nan", vec![Vec2::new(f64::NAN, 0.)]),
        ("nonfinite", vec![Vec2::new(0., f64::INFINITY)]),
        ("centroid-overflow", vec![Vec2::new(f64::MAX, 0.); 2]),
        ("order-overflow", vec![Vec2::new(f64::MAX, 0.), Vec2::new(f64::MAX, 0.), Vec2::new(-f64::MAX, 0.)]),
        ("distance-overflow", vec![Vec2::new(1e155, 0.), Vec2::new(-1e155, 0.)]),
        ("empty", vec![]),
    ] {
        match point_set_summary(&points) {
            Ok(value) => println!("{name}\t1\t{:.17e}\t{:.17e}\t{:.17e}",
                value.centroid.x, value.centroid.y, value.mean_distance),
            Err(_) => println!("{name}\t0\t0\t0\t0"),
        }
    }
}
