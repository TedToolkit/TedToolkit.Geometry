use solidcore::{geom::axis2_placement::Axis2Placement, math::Vec3};

fn main() {
    let origin = Vec3::new(1., 2., 3.);
    let frame = Axis2Placement::new(origin, Vec3::Y, Vec3::Z);
    let point = Vec3::new(4., 5., -1.);
    let vector = Vec3::new(1., 2., 4.);
    write_vec("world-point", frame.transform_point(point));
    write_vec("world-vector", frame.transform_vector(vector));
    write_vec("mirror-point", frame.mirror_point(point));
    write_vec("mirror-vector", frame.mirror_vector(vector));
    write_frame("inverse", frame.invert());
    let target = Axis2Placement::new(Vec3::new(-5., 1., 2.), Vec3::Z, Vec3::X);
    write_frame("alignment", Axis2Placement::from_to(&frame, &target));
    let mirror = frame.mirror_matrix();
    print!("mirror-matrix");
    for v in mirror.into_iter().flatten() {
        print!("\t{v:.17e}");
    }
    println!();

    let up = Axis2Placement::new(origin, Vec3::X, Vec3::Y);
    let reverse = Axis2Placement::new(Vec3::new(1., 2., 9.), Vec3::Y, Vec3::X);
    let mut offset = up;
    offset.translate(Vec3::new(1e-6, 0., 0.));
    let mut tilt = up;
    tilt.rotate_about_axis_at_point(1e-4, origin, Vec3::Y);
    let tests = [
        up.are_coaxial(&reverse, 1e-9, 10.),
        up.are_coaxial(&offset, 1e-7, 1.),
        up.are_coaxial(&offset, -1e-5, 1.),
        up.are_coaxial(&tilt, 5e-4, 1.),
        up.are_coaxial(&tilt, 5e-4, 10.),
        tilt.are_coaxial(&up, 5e-4, 10.),
    ];
    print!("coaxial");
    for value in tests { print!("\t{}", u8::from(value)); }
    println!();
}

fn write_frame(name: &str, value: Axis2Placement) {
    print!("{name}");
    for v in [value.origin(), value.x_axis(), value.y_axis(), value.z_axis()] {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", v.x, v.y, v.z);
    }
    println!();
}

fn write_vec(name: &str, v: Vec3) {
    println!("{name}\t{:.17e}\t{:.17e}\t{:.17e}", v.x, v.y, v.z);
}
