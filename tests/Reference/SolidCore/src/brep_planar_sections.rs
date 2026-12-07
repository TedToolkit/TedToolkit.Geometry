use solidcore::{Brep, Kernel, Vec3, intersect::api_intersectors::intersect_brep_with_plane,
    primitive::api_primitives::create_box, topology::brep::planar_section::{PlanarSectionOptions, SectionOutputs, create_planar_section_curves}};

pub(super) fn run() {
    let mut kernel = Kernel::default();
    for (key, p, normal) in [("mid", Vec3::new(5., 0., 0.), Vec3::X), ("coplanar", Vec3::ZERO, Vec3::X),
        ("edge", Vec3::ZERO, Vec3::new(1., 1., 0.)), ("miss", Vec3::new(20., 0., 0.), Vec3::X)] {
        let body = create_box(&mut kernel, Vec3::ZERO, 10., 10., 10.).unwrap();
        capture(&kernel, body, key, p, normal);
    }
    let body = super::boolean_face_selection::annulus(&mut kernel, 0., 5.);
    capture(&kernel, body, "annulus", Vec3::new(0., 0., 2.), Vec3::Z);
}

fn capture(k: &Kernel, mut b: Brep, key: &str, point: Vec3, normal: Vec3) {
    let curves = intersect_brep_with_plane(k, &mut b, point, normal).unwrap();
    let opts = PlanarSectionOptions {
        outputs: SectionOutputs { curves_3d: true, faces: true, uv_curves: false },
        ..PlanarSectionOptions::default()
    };
    let owners = create_planar_section_curves(k, &mut b, point, normal.unitize().unwrap(), &opts).unwrap().faces.unwrap();
    assert_eq!(curves.len(), owners.len());
    let mut row = vec![curves.len() as f64];
    for (curve, owner) in curves.iter().zip(owners) {
        let bounds = curve.natural_interval();
        let sample = |fraction| curve.evaluate_point(k, bounds.evaluate(fraction)).unwrap();
        let a = sample(0.);
        let m = sample(0.5);
        let z = sample(1.);
        if key == "annulus" {
            row.extend([a.x.hypot(a.y), a.z, m.x.hypot(m.y), m.z, z.x.hypot(z.y), z.z, a.distance(z)]);
        } else {
            row.extend([a.x, a.y, a.z, z.x, z.y, z.z]);
        }
        assert!(b.face(owner).is_ok());
    }
    super::row(&format!("brep-planar-section-{key}"), row);
}
