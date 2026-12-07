use solidcore::{Result, geom::polar_box::PolarBox, math::Vec3};

fn main() -> Result<()> {
    let mut states = PolarBox::new();
    emit("empty", &states)?;
    for (name, direction) in [
        ("point", Vec3::new(0., 0., 2.)),
        ("arc", Vec3::new(1., 0., 1.)),
        ("region", Vec3::new(0., 1., 1.)),
        ("unbounded", -Vec3::Z),
    ] {
        states.add_vector(direction, None);
        emit(name, &states)?;
    }

    let azimuth = |a: f64| Vec3::new(a.cos(), a.sin(), 0.);
    let mut seeded = PolarBox::new();
    seeded.add_vector(Vec3::X, Some(Vec3::Z));
    seeded.add_vector(azimuth(0.25), None);
    seeded.add_vector(azimuth(-0.15), None);
    emit("seeded-collapse", &seeded)?;

    let mut narrow = PolarBox::new();
    narrow.add_vector(Vec3::X, Some(Vec3::Z));
    narrow.add_vector(direction(2e-5, 0.35), None);
    narrow.add_vector(direction(1e-5, -0.20), None);
    narrow.expand_absolute(-9.8e-6);
    emit("thin-before", &narrow)?;
    let middle = direction(1e-5, 0.10);
    narrow.add_vector(middle, None);
    emit("thin-collapse", &narrow)?;
    let rebuilt = narrow.compute_polar_coord(middle)?;
    println!("thin-middle\t{:.17e}\t{:.17e}", rebuilt.x, rebuilt.y);
    let [p, a, b] = *narrow.basis();
    let added = p * 0.10_f64.cos() - b * 0.10_f64.sin() + a * (0.12_f64.tan() * 0.10_f64.cos());
    narrow.add_vector(added, None);
    emit("thin-reopened", &narrow)?;

    let mut initial = PolarBox::new();
    for v in [Vec3::X, Vec3::new(1., 0., 4e-7).unitize_or_z(), azimuth(0.30), azimuth(-0.18)] {
        initial.add_vector(v, None);
    }
    emit("unseeded-collapse", &initial)?;
    let mut rejected_inset = PolarBox::from_vector(Vec3::X);
    rejected_inset.add_vector(Vec3::new(1., 0., 0.5), None);
    rejected_inset.expand_absolute(-1.);
    emit("arc-over-inset", &rejected_inset)?;
    let mut inset_region = narrow;
    inset_region.expand_absolute(-5.);
    let domain = inset_region.domain();
    let (lo, hi) = (domain.min(), domain.max());
    println!("region-over-inset\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
        inset_region.state().code(), lo.x, lo.y, hi.x, hi.y);
    Ok(())
}

fn direction(u: f64, v: f64) -> Vec3 {
    Vec3::new(u.cos(), v.tan() * u.cos(), -u.sin()).unitize_or_z()
}

fn emit(name: &str, box3: &PolarBox) -> Result<()> {
    let state = box3.state();
    print!("{name}\t{}\t{:.17e}", state.code(), box3.polar_area());
    if let Ok(boundary) = box3.boundary_vectors() {
        let domain = box3.domain();
        let (lo, hi) = (domain.min(), domain.max());
        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{}", lo.x, lo.y, hi.x, hi.y, boundary.len());
        for vector in box3.basis().iter().chain(&boundary) {
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", vector.x, vector.y, vector.z);
        }
    }
    println!();
    Ok(())
}
