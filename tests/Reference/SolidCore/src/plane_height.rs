use solidcore::{geom::plane_height::{faces_back, is_face_on_plane_at, is_point_at, is_square_plane_at, plane_departures}, math::Vec3};

fn main() {
    let (origin, x, y, z) = (Vec3::new(1., 2., 3.), Vec3::X, Vec3::Y, Vec3::Z);
    let at = |height, normal| is_square_plane_at(Vec3::new(9., -4., height), normal, origin, z, 5., 1e-6);
    let flat = [Vec3::new(0., 0., 10.), Vec3::new(1000., 0., 10.),
        Vec3::new(1000., 1000., 10.), Vec3::new(0., 1000., 10.)];
    let tilt = Vec3::new(0., -4e-5, 1. - 8e-10);
    let tilted = flat.map(|p| Vec3::new(p.x, p.y, p.z + 4e-5 * p.y));
    let a = Vec3::new(-15., 0., 5.);
    let b = Vec3::new(0., 15., 5.);
    emit("planes", [at(8., z), at(8., -z), at(8. + 0.5e-6, z), at(8. + 2e-6, z), at(8., x),
        at(8., Vec3::new(1e-8, 0., 1.)), at(f64::NAN, z)]);
    emit("faces", [is_face_on_plane_at(z, &flat, z, 10., 1e-3), is_face_on_plane_at(-z, &flat, z, 10., 1e-3),
        is_face_on_plane_at(z, &[], z, 10., 1e-3), is_face_on_plane_at(tilt, &tilted, z, 10., 1e-3),
        is_point_at(Vec3::new(5., 5., 10. + 5e-4), z, 10., 1e-3),
        is_point_at(tilted[2], z, 10., 1e-3)]);
    emit("sections", [faces_back(y, a, -x, b), faces_back(y, a, x, b), faces_back(z, a, -x, b),
        faces_back(z, Vec3::ZERO, -z, Vec3::new(3., 0., 10.))]);

    let heights = [2., -2., 0., 0., 1., 0.];
    let points: Vec<_> = heights.iter().enumerate().map(|(i, &h)| Vec3::new(i as f64, 0., h)).collect();
    print!("departures");
    for (segment, point) in plane_departures(&points, Vec3::ZERO, z, 1e-9) {
        print!("\t{}\t{:.17e}\t{:.17e}\t{:.17e}", segment, point.x, point.y, point.z);
    }
    println!();
}

fn emit<const N: usize>(name: &str, values: [bool; N]) {
    print!("{name}");
    for value in values {
        print!("\t{}", u8::from(value));
    }
    println!();
}
