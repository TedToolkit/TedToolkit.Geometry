use solidcore::math::{Vec2, Vec3};

fn main() {
    let v = Vec2::new(3., 4.);
    let swap = v.swap_xy();
    let rotate = v.rotate(std::f64::consts::FRAC_PI_2);
    let unit = v.unitize().unwrap();
    println!("arithmetic\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
        v.length_squared(), v.length(), v.max_dimension(), swap.x, swap.y, rotate.x, rotate.y, unit.x, unit.y);

    let a = Vec2::new(5., 1.);
    let b = Vec2::new(1., 4.);
    println!("distance\t{:.17e}\t{:.17e}\t{}\t{}\t{}",
        a.distance(b), a.distance_squared(b), u8::from(a.closer_than(5., b)),
        u8::from(a.closer_than(4.999_999, b)), u8::from(a.closer_than(-1., a)));

    let a = Vec2::from_xy(Vec3::new(1., 2., 7.));
    let close = Vec2::new(1. + 1e-13, 2.);
    let far = Vec2::new(1. + 1e-10, 2.);
    let nan = Vec2::new(f64::NAN, 0.);
    let direction = Vec2::new(1., 0.);
    println!("comparison\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
        u8::from(a.approx_eq(close)), u8::from(a.approx_ne(close)), u8::from(a.approx_eq(far)),
        u8::from(a.approx_ne(far)), u8::from(a.approx_eq(nan)), u8::from(a.approx_ne(nan)),
        u8::from(direction.is_zero(1.)), u8::from(direction.is_zero(1.5)));
    let guarded = a / 1e-13;
    let quotient = a / -2.;
    let at_limit = a / 2e-12;
    let zero_divided_by_zero = Vec2::ZERO / 0.;
    println!("division\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{}\t{}",
        guarded.x, guarded.y, quotient.x, quotient.y, at_limit.x, at_limit.y,
        u8::from(zero_divided_by_zero.x.is_nan()), u8::from(zero_divided_by_zero.y.is_nan()));

    let x = Vec2::new(1., 0.);
    for (name, a, b) in [
        ("ordinary", Vec2::new(1., 4.), Vec2::new(5., 1.)),
        ("orthogonal", Vec2::new(0., 2.), x),
        ("opposed", x, -x),
        ("snap-aligned", x, Vec2::new(1., -1e-13)),
        ("snap-opposed", x, Vec2::new(-1., -1e-13)),
        ("tiny", x, Vec2::new(1e-13, 0.)),
        ("threshold", x, Vec2::new(1e-12, 0.)),
    ] {
        let signed = a.ccw_angle_between(b);
        let unsigned = a.angle_between(b);
        let unit = b.unitize();
        println!("{name}\t{}\t{:.17e}\t{:.17e}\t{}", u8::from(signed.is_ok()),
            signed.unwrap_or_default(), unsigned.unwrap_or_default(), u8::from(unit.is_ok()));
    }
}
