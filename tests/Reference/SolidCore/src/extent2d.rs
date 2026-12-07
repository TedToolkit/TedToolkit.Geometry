use solidcore::{geom::extent2d::Extent2d, math::{INFINITE_PARAMETER, Vec2}};

fn main() {
    let base = Extent2d::from_bounds(1., 2., 3., 4.);
    let overlap = Extent2d::from_bounds(0., 0., 4., 3.);
    let separate = Extent2d::from_bounds(-4., -2., -3., -1.);
    bounds("union", base.union(&separate));
    bounds("intersection", base.intersect(&overlap).unwrap());
    println!("relations\t{}\t{}\t{}\t{:.17e}", u8::from(base.intersect(&separate).is_ok()),
        u8::from(base.are_disjoint(&separate, 0.)), u8::from(base.are_disjoint(&overlap, 0.)),
        base.max_boundary_dist(&separate));
    let mut scaled = base;
    scaled.scale(0.5, Some(-2.));
    bounds("scale", scaled);
    let mut unbounded = Extent2d::from_bounds(-INFINITE_PARAMETER, 0., 1., INFINITE_PARAMETER);
    unbounded.expand_absolute(1.);
    bounds("expand-unbounded", unbounded);

    let unit = Extent2d::from_bounds(0., 0., 1., 1.);
    for (name, point) in [("corner", Vec2::new(0., 1.)), ("interior", Vec2::new(0.5, 0.5)),
        ("outside", Vec2::new(4., 5.)), ("support-line", Vec2::new(0., 3.))] {
        let (contains, distance) = unit.contains_point_dist(point, 0.);
        let (on, inward) = unit.is_point_on_boundary(point, 1e-12);
        println!("{name}\t{}\t{distance:.17e}\t{}\t{}\t{:.17e}\t{:.17e}",
            u8::from(contains), unit.point_boundaries(point, 1e-12), u8::from(on), inward.x, inward.y);
    }
    let thin = Extent2d::from_bounds(0., 0., 0., 1.);
    let uv = thin.inversion(Vec2::new(0., 0.5), 1e-12).unwrap();
    let mapped = thin.point_map_to_domain(Vec2::new(0., 0.5), &base, true).unwrap();
    let rejected = thin.inversion(Vec2::new(2., 0.5), 1e-12).is_err();
    println!("map\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{}", uv.x, uv.y, mapped.x, mapped.y,
        u8::from(rejected));

    for (name, start, vector, end) in [
        ("diagonal", Vec2::new(0.5, 0.5), Vec2::new(2., 1.), 1.),
        ("outward", Vec2::new(0., 0.5), Vec2::new(-1., 0.), 1.),
        ("reverse", Vec2::new(0.5, 0.5), Vec2::new(0., 1.), -2.),
        ("miss", Vec2::new(-1., 2.), Vec2::new(1., 0.), 1.),
    ] {
        let clipped = unit.clip_line(start, vector, end);
        if let Some(interval) = unit.intersect_with_infinite_line(start, vector, None, None) {
            println!("{name}\t{clipped:.17e}\t1\t{:.17e}\t{:.17e}", interval.min(), interval.max());
        } else {
            println!("{name}\t{clipped:.17e}\t0");
        }
    }
}

fn bounds(name: &str, extent: Extent2d) {
    let (min, max) = (extent.min(), extent.max());
    println!("{name}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{}\t{}", min.x, min.y, max.x, max.y,
        u8::from(extent.is_bounded()), u8::from(extent.has_negative_area()));
}
