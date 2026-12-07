use solidcore::{geom::periodic_extent1d::PeriodicExtent1d, math::BIG_DOUBLE};

fn main() {
    let empty = PeriodicExtent1d::from_parts(BIG_DOUBLE, -BIG_DOUBLE, 1., false);
    let ordinary = PeriodicExtent1d::from_parts(0.2, 0.4, 1., false);
    let wrapped = PeriodicExtent1d::from_parts(0.8, 0.1, 1., false);
    for (name, mut extent, from, to, forward) in [
        ("empty-fill", empty, 0.2, 0.3, true),
        ("empty-wrap", empty, 0.8, 0.2, true),
        ("empty-backward", empty, 0.5, 0.2, false),
        ("empty-full", empty, 0., 1., true),
        ("extend", ordinary, 0.3, 0.6, true),
        ("extend-wrap", ordinary, 0.9, 0.3, true),
        ("disjoint", ordinary, 0.6, 0.7, true),
        ("disjoint-wrap", wrapped, 0.3, 0.5, true),
        ("outside", ordinary, 1.5, 0.3, true),
    ] {
        let accepted = extent.add_interval(from, to, forward).is_ok();
        row(name, accepted, &extent);
    }

    let mut changed = ordinary;
    let ok = changed.set_min_max(0.5, 0.5, None, true).is_ok();
    row("set-point", ok, &changed);
    let ok = changed.set_min_max(0.5, 0.5, Some(2.), false).is_ok();
    row("set-full", ok, &changed);
    let ok = changed.set_min_max(-0.5, 0.5, None, false).is_ok();
    row("set-invalid", ok, &changed);

    for (name, mut extent) in [
        ("complement-empty", empty),
        ("complement-full", PeriodicExtent1d::full(1.)),
        ("complement-point", PeriodicExtent1d::from_parts(0.3, 0.3, 1., false)),
        ("complement-regular", ordinary),
    ] {
        extent.complement();
        row(name, true, &extent);
    }
    for (name, extent) in [
        ("ordinary", ordinary),
        ("wrapped", wrapped),
        ("wrapped-low", PeriodicExtent1d::from_parts(0.9, 0.2, 1., false)),
        ("point", PeriodicExtent1d::from_parts(0.2, 0.2, 1., false)),
        ("empty", empty),
    ] {
        let booleans = [extent.contains_value(0.2), extent.contains_value(0.95),
            extent.contains_value(0.05), extent.is_contained_by(&wrapped),
            extent.are_disjoint(&ordinary)];
        print!("{name}\t{:.17e}", extent.mid());
        for flag in booleans { print!("\t{}", u8::from(flag)); }
        for value in [-0.25, 1.25, 1e-13, 1. - 1e-13, 2.25] {
            print!("\t{:.17e}", extent.normalize_value(value));
        }
        println!();
    }
}

fn row(name: &str, ok: bool, extent: &PeriodicExtent1d) {
    println!("{name}\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{}\t{}\t{}",
        u8::from(ok), extent.min(), extent.max(), extent.period(),
        u8::from(extent.is_full_period()), u8::from(extent.is_empty()), u8::from(extent.crosses_seam()));
}
