use solidcore::geom::extent1d::{Extent1d, ExtentNd};

fn main() {
    let mut domain = ExtentNd::new(3);
    *domain.get_mut(0).unwrap() = Extent1d::from_min_max(0., 1.);
    *domain.get_mut(1).unwrap() = Extent1d::from_min_max(0., 2.);
    domain.get_mut(2).unwrap().set_unbounded();
    let periodic = [false, true, false];
    let mut out = vec![9., -4., 15.];
    let mut counts = vec![5, 3, 8];
    let mixed = domain.clamp_vector(&[2., 3., 7.], Some(&periodic), &mut out, Some(&mut counts)).unwrap();
    emit("mixed", mixed, &out, &counts);
    let tiny = domain.clamp_vector(&[-5e-13, 4., -7.], Some(&periodic), &mut out, Some(&mut counts)).unwrap();
    emit("tolerance", tiny, &out, &counts);
    let plain = domain.clamp_vector(&[-2., 5., 1.], None, &mut out, None).unwrap();
    emit("without-counts", plain, &out, &[]);
    println!("short-input\t{}", u8::from(domain.clamp_vector(&[1.], None, &mut out, None).is_err()));
}

fn emit(name: &str, changed: bool, values: &[f64], counts: &[u64]) {
    print!("{name}\t{}", u8::from(changed));
    for value in values {
        print!("\t{value:.17e}");
    }
    for count in counts {
        print!("\t{count}");
    }
    println!();
}
