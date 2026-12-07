use solidcore::math::Vec3;

fn main() {
    for (name, scale) in [
        ("ordinary", 1.), ("tiny", 1e-200), ("huge", 1e200),
        ("smaller", 1e-300), ("larger", 1e300),
    ] {
        let (length, direction) = Vec3::new(3. * scale, 0., 4. * scale).length_and_unit().unwrap();
        println!("{name}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            length / scale, direction.x, direction.y, direction.z);
    }
    let (length, direction) = Vec3::new(f64::MAX, f64::MAX, 0.).length_and_unit().unwrap();
    println!("overflow\t{}\t{:.17e}\t{:.17e}\t{:.17e}",
        u8::from(length.is_infinite()), direction.x, direction.y, direction.z);
    println!("invalid\t{}\t{}\t{}", u8::from(Vec3::ZERO.length_and_unit().is_none()),
        u8::from(Vec3::new(f64::NAN, 0., 1.).length_and_unit().is_none()),
        u8::from(Vec3::new(0., f64::NEG_INFINITY, 1.).length_and_unit().is_none()));

    for (name, a, b) in [
        ("first-pivot", Vec3::new(3., 2., 7.), Vec3::new(1., -1., 4.)),
        ("second-pivot", Vec3::new(0., 1., 3.), Vec3::new(4., 5., 23.)),
        ("equal-pivot", Vec3::new(1., 2., 5.), Vec3::new(-1., 2., 3.)),
        ("singular", Vec3::new(1., 2., 3.), Vec3::new(2., 4., 6.)),
    ] {
        if let Ok(p) = a.solve_two_linear_equations(b) {
            println!("{name}\t1\t{:.17e}\t{:.17e}", p.x, p.y);
        } else {
            println!("{name}\t0");
        }
    }
    let a = Vec3::new(2., -1., 3.);
    let b = Vec3::new(1., 4., -2.);
    let da = Vec3::new(-2., 3., 1.);
    let db = Vec3::new(3., 0., -4.);
    let cross = a.cross(b);
    let derivative = a.derivative_of_cross_product(b, da, db);
    println!("cross\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
        a.length(), a.length_squared(), a.dot(b), cross.x, cross.y, cross.z,
        derivative.x, derivative.y, derivative.z);
}
