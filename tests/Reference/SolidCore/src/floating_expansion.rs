use solidcore::math;
use solidcore::math::Vec3;

#[path = "../../../../.reference/solidcore-legacy/crates/solidcore/src/geom/expansion.rs"]
mod expansion;
use expansion::{add, cross, det3, dot, is_zero, product, scale, sign, sub, to_f64};

fn main() {
    observe("decimal-cancel", &sub(&add(&[0.1], &[0.2]), &[0.3]));
    observe("lost-unit", &sub(&add(&[1e16], &[1.]), &[1e16]));
    observe("commuted-product", &sub(&product(3., 0.1).unwrap(), &product(0.1, 3.).unwrap()));
    observe("scaled", &scale(&product(3., 0.1).unwrap(), 2.5).unwrap());
    observe("dot", &dot(Vec3::new(1e16, 1., 1e16), Vec3::new(1., 1., -1.)).unwrap());

    let a = Vec3::new(0.1, 0.7, 0.3);
    let b = Vec3::new(0.9, 0.2, 0.4);
    for (key, value) in ["cross-x", "cross-y", "cross-z"].into_iter().zip(cross(a, b).unwrap()) {
        observe(key, &value);
    }
    observe("dependent", &det3(a, b, a).unwrap());
    observe("near-dependent", &det3(a, b, Vec3::new(a.x, a.y, a.z.next_up())).unwrap());

    let threshold = 2.0_f64.powi(-484);
    observe("lowest-product", &product(threshold, threshold).unwrap());
    print!("range");
    for (a, b) in [
        (1e-200, 1e-200), (1e-160, 1e-160), (1e-310, 1.), (1., -f64::from_bits(1)),
        (f64::MAX, 2.), (f64::NAN, 1.), (0., f64::INFINITY), (0., 1e-310), (1e-140, 1e-140),
    ] {
        print!("\t{}", u8::from(product(a, b).is_some()));
    }
    println!("\t{}", u8::from(det3(Vec3::X, Vec3::Y, Vec3::new(0., 0., 1e-310)).is_some()));
}

fn observe(name: &str, terms: &[f64]) {
    print!("{name}\t{}\t{}\t{:.17e}", u8::from(is_zero(terms)), sign(terms), to_f64(terms));
    for value in terms {
        print!("\t{value:.17e}");
    }
    println!();
}
