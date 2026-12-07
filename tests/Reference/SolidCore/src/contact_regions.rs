use solidcore::{
    Kernel, Vec3,
    geom::tol::{coincidence_reach_3d, within_coincidence_tol, within_contact_tol},
    math::Point3,
    topology::proto_topology::p1::proto::DeclaredContact,
};

pub(super) fn run() {
    let k = Kernel::default();
    let point = |x, y| Point3::new(x, y, 0.);
    let segment = |a, b, radius| DeclaredContact { a, b, radius };
    let parallel = |off, radius| segment(point(-0.5, off), point(1.5, off), radius);
    let flat = parallel(0., 1e-5);
    let thin = parallel(0., 1e-7);
    let slanted = segment(point(-0.5, -1e-9), point(1.5, 1e-9), 1e-12);
    let across = segment(point(-1., 0.), point(1., 0.), 1e-12);
    for (name, a, b) in [
        ("contact-regions-grazing", across, slanted),
        ("contact-regions-separated", flat, parallel(1.5e-5, 1e-5)),
        ("contact-regions-within", flat, parallel(0.9e-5, 1e-5)),
        ("contact-regions-larger", flat, parallel(2.5e-5, 3e-5)),
        ("contact-regions-beyond-larger", flat, parallel(3.1e-5, 3e-5)),
        ("contact-regions-floor", thin, parallel(0.9e-5, 1e-7)),
        ("contact-regions-beyond-floor", thin, parallel(1.1e-5, 1e-7)),
        ("contact-regions-ball-separated", flat, DeclaredContact::of_point(point(0.3, 1.5e-5), 1e-5)),
        ("contact-regions-ball-within", flat, DeclaredContact::of_point(point(0.3, 0.9e-5), 1e-5)),
        ("contact-regions-nan", flat, DeclaredContact::of_point(point(f64::NAN, 0.), 1.)),
    ] {
        super::row(name, [a.overlaps(&k, &b), b.overlaps(&k, &a)].map(flag));
    }

    let position = point(1e-4, 0.);
    for (name, enclosure) in [
        ("contact-crossing-capped", Some((0.002, 1e-7))),
        ("contact-crossing-local", Some((0.0004, 1e-7))),
        ("contact-crossing-ball", None),
    ] {
        let region = DeclaredContact::of_crossing(position, 1e-6, Vec3::X, enclosure, 1e-3);
        super::row(name, [region.a.x, region.b.x, region.radius, flag(region.holds(point(4.5e-4, 0.))),
            flag(region.holds(point(4.5e-4, 1e-4))), flag(region.holds(point(-0.0015, 0.)))]);
    }

    let reach = coincidence_reach_3d(&k, 1e-7, 3e-5, 1.5);
    super::row("contact-coincidence-rule", [reach, flag(within_coincidence_tol(&k, reach, 1e-7, 3e-5, 1.5)),
        flag(within_coincidence_tol(&k, reach.next_up(), 1e-7, 3e-5, 1.5)),
        flag(within_coincidence_tol(&k, 0., f64::NAN, 3e-5, 1.5)),
        flag(within_contact_tol(1e-5_f64.next_up(), 1e-5, 1.5)),
        flag(within_contact_tol(1e-5 + 1e-14, 1e-5, 1.5))]);
}

fn flag(status: bool) -> f64 { f64::from(u8::from(status)) }
