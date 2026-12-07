use solidcore::curve::curve::Curve;
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::primitive::api_curves::{create_circle, create_line_segment};
use solidcore::primitive::api_trim_ops::create_planar_faces;
use solidcore::primitive::primitive_creation::{model::PrimitiveModel, p3::PrimitiveAccess};
use solidcore::sweep::rotational_sweep_geometry::RotationalSweepGeometry;
use solidcore::sweep::topology_sweep::geometry::SweepGeometry;
use solidcore::sweep::trans_sweep_geometry::TranslationalSweepGeometry;
use solidcore::topology::brep::p1::faces;
use solidcore::{Kernel, Point3, Vec3};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let point = Point3::new(2.0, -3.0, 4.0);
    for (name, direction) in [
        ("linear-tie-x", Vec3::new(1.0, -1.0, 3.0)),
        ("linear-tie-y", Vec3::new(-5.0, 1.0, -1.0)),
        ("linear-oblique", Vec3::new(12.0, 5.0, 3.0)),
        ("linear-short", Vec3::Z * 4e-13),
        ("linear-zero", Vec3::ZERO),
    ] {
        let motion = SweepGeometry::Translation(TranslationalSweepGeometry::new(direction));
        emit_motion(name, &motion, point)?;
    }

    for (name, point, center, axis, degrees) in [
        ("rotation-oblique", point, Point3::new(1.5, 2.0, -5.0), Vec3::new(1.0, 2.0, 3.0), 70.0),
        ("rotation-negative", point, Point3::new(1.0, 2.0, 0.0), -Vec3::Z, 120.0),
        ("rotation-full", point, Point3::new(1.0, 2.0, 0.0), Vec3::Z, 360.0),
        ("rotation-near-full", point, Point3::new(1.0, 2.0, 0.0), Vec3::Z, 360.0 - 5e-13),
        ("rotation-on-axis", Vec3::Z * 12.0, Point3::ZERO, Vec3::Z, 90.0),
        ("rotation-scaled-axis-zone", Point3::new(0.001, 0.0, 1e10), Point3::ZERO, Vec3::Z, 90.0),
    ] {
        let motion = SweepGeometry::Rotation(RotationalSweepGeometry::new(center, axis, degrees, 1e-5));
        emit_motion(name, &motion, point)?;
    }

    for (name, degrees, repeats) in [
        ("closure-open", 59.0, 6), ("closure-closed", 60.0, 6),
        ("closure-slightly-short", 120.0 - 2e-13, 3),
        ("closure-slightly-long", 180.0 + 2e-13, 2),
        ("closure-over", 180.1, 2), ("closure-zero", 360.0, 0)
    ] {
        let motion = SweepGeometry::Rotation(RotationalSweepGeometry::new(Point3::ZERO, Vec3::Z, degrees, 1e-5));
        let observed = match motion.is_sweep_closed(repeats) {
            Ok(closed) => i32::from(closed),
            Err(_) => -1,
        };
        println!("{name}\t{observed}");
    }
    axis_classification()
}

fn emit_motion(name: &str, motion: &SweepGeometry, point: Point3) -> Result<(), Box<dyn Error>> {
    if let Ok(start) = motion.start_coord_system(point) {
        print!("{name}\t1");
        frame(start);
        frame(motion.end_coord_system(point)?);
    } else {
        print!("{name}\t0");
    }
    frame(motion.sweep_transform()?);
    println!();
    Ok(())
}

fn frame(frame: Axis2Placement) {
    for v in [frame.origin(), frame.x_axis(), frame.y_axis(), frame.z_axis()] {
        print!("\t{:.17}\t{:.17}\t{:.17}", v.x, v.y, v.z);
    }
}

fn axis_classification() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    let corners = [
        Point3::new(-2.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0),
        Point3::new(2.0, 3.0, 0.0), Point3::new(-2.0, 3.0, 0.0),
    ];
    let rectangle = (0..4).map(|i| create_line_segment(corners[i], corners[(i + 1) % 4]).map(Curve::from))
        .collect::<solidcore::Result<Vec<_>>>()?;
    let circle = [Curve::from(create_circle(Point3::ZERO, 2.0)?)];
    let ring = [circle[0].clone(), Curve::from(create_circle(Point3::ZERO, 1.0)?)];
    let oblique = Vec3::new((0.137_f64).cos(), (0.137_f64).sin(), 0.0);
    let normal = Vec3::Z.cross(oblique);
    for (name, profile, center, axis, span) in [
        ("axis-crosses", rectangle.as_slice(), Vec3::Y, Vec3::X, 5.0),
        ("axis-boundary", rectangle.as_slice(), Vec3::ZERO, Vec3::X, 5.0),
        ("axis-outside", rectangle.as_slice(), -Vec3::Y, Vec3::X, 5.0),
        ("axis-curved-sliver", &circle, normal * 1.9999, oblique, 5.0),
        ("axis-tangent", &circle, Vec3::Y * 2.0, Vec3::X, 5.0),
        ("axis-transverse", &circle, Vec3::ZERO, Vec3::Z, 5.0),
        ("axis-in-hole", &ring, Vec3::ZERO, Vec3::X, 0.5),
        ("axis-through-hole-and-material", &ring, Vec3::ZERO, Vec3::X, 5.0),
    ] {
        let brep = create_planar_faces(&mut kernel, profile)?;
        let face = *faces(&brep, None)?.first().ok_or("expected one planar face")?;
        let mut model = PrimitiveModel::new(&mut kernel, brep);
        let segment = Curve::from(create_line_segment(center - axis * span, center + axis * span)?);
        let inside = model.axis_inside_face((PrimitiveModel::MAIN, face), &segment)?;
        println!("{name}\t{}", i32::from(inside));
    }
    Ok(())
}
