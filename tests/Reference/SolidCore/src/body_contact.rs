// Replays tests/contact_between_bodies.rs with the pinned kernel.
use solidcore::{
    boolean::api_brep::boolean_difference,
    geom::certified::Verdict,
    kernel::UpstreamFixes,
    primitive::api_primitives::{create_box, create_cylinder, create_planar_circle, create_plane, create_sphere},
    query::contact::{boundary_distance, meets, Contact},
    topology::brep::mirror::transform_matrix,
    Brep, Kernel, Point3,
};
use std::error::Error;
use solidcore_ops::{Body, Error as OpsError};

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let mut a = cube(&mut k, [0.; 3], 1.)?;
    let mut b = cube(&mut k, [1., 0., 0.], 1.)?;
    check(&k, "face-touch", &mut a, &mut b, 1e-12)?;
    let mut b = cube(&mut k, [1. + 1e-9, 0., 0.], 1.)?;
    check(&k, "small-gap-yes", &mut a, &mut b, 1e-8)?;
    check(&k, "small-gap-no", &mut a, &mut b, 1e-10)?;
    distance(&k, "small-gap-distance", &mut a, &mut b)?;

    let mut b = cube(&mut k, [1., 0.5, 0.5], 1.)?;
    check(&k, "face-overlap", &mut a, &mut b, 1e-12)?;
    let mut b = cube(&mut k, [0., -0.5, -0.5], 1.)?;
    let (sin, cos) = std::f64::consts::FRAC_PI_4.sin_cos();
    // The pinned API takes a homogeneous 4-by-4 matrix.
    let matrix = [
        [1., 0., 0., 0.], [0., cos, sin, 0.], [0., -sin, cos, 0.],
        [0., 0.5, 1. + std::f64::consts::FRAC_1_SQRT_2, 1.],
    ];
    transform_matrix(&mut k, &mut b, &matrix, true)?;
    check(&k, "edge-face", &mut a, &mut b, 1e-12)?;
    let mut b = cube(&mut k, [0.5; 3], 1.)?;
    check(&k, "interpenetrating", &mut a, &mut b, 1e-12)?;
    let mut b = cube(&mut k, [5., 0., 0.], 1.)?;
    check(&k, "far-boxes", &mut a, &mut b, 0.1)?;
    distance(&k, "far-boxes-distance", &mut a, &mut b)?;

    let mut outer = cube(&mut k, [0.; 3], 3.)?;
    let mut inner = cube(&mut k, [1.; 3], 1.)?;
    check(&k, "containment", &mut outer, &mut inner, 1e-3)?;
    check(&k, "containment-swapped", &mut inner, &mut outer, 1e-3)?;
    distance(&k, "containment-distance", &mut outer, &mut inner)?;

    let mut sphere = create_sphere(&mut k, Point3::ZERO, 1.)?;
    let mut far_sphere = create_sphere(&mut k, Point3::new(3., 0., 0.), 1.)?;
    check(&k, "spheres-separated", &mut sphere, &mut far_sphere, 0.5)?;
    check(&k, "spheres-within-tolerance", &mut sphere, &mut far_sphere, 2.)?;
    distance(&k, "spheres-distance", &mut sphere, &mut far_sphere)?;
    let mut crossing = create_sphere(&mut k, Point3::new(1.5, 0., 0.), 1.)?;
    check(&k, "spheres-crossing", &mut sphere, &mut crossing, 1e-9)?;

    let mut cylinder = create_cylinder(&mut k, Point3::new(0.5, 0.5, 0.5), 0.3, 1.)?;
    check(&k, "cylinder-piercing", &mut a, &mut cylinder, 1e-9)?;
    let mut cylinder = create_cylinder(&mut k, Point3::new(1.5, 0.5, 0.), 0.5, 1.)?;
    check(&k, "cylinder-tangent", &mut a, &mut cylinder, 1e-9)?;
    let mut cylinder = create_cylinder(&mut k, Point3::new(1.75, 0.5, 0.), 0.5, 1.)?;
    check(&k, "cylinder-gap-no", &mut a, &mut cylinder, 0.24)?;
    check(&k, "cylinder-gap-yes", &mut a, &mut cylinder, 0.26)?;
    distance(&k, "cylinder-gap-distance", &mut a, &mut cylinder)?;

    let plate = create_box(&mut k, Point3::ZERO, 4., 4., 1.)?;
    let hole = create_cylinder(&mut k, Point3::new(2., 2., -1.), 1., 3.)?;
    let mut plate = boolean_difference(&mut k, plate, hole)?;
    let mut peg = create_cylinder(&mut k, Point3::new(2., 2., -2.), 0.75, 5.)?;
    check(&k, "peg-clearance", &mut plate, &mut peg, 0.1)?;
    distance(&k, "peg-distance", &mut plate, &mut peg)?;
    disk_rim(&mut k)?;
    portable_queries(&mut k)?;
    Ok(())
}

fn portable_queries(k: &mut Kernel) -> Result<(), Box<dyn Error>> {
    let first = Body::from_kernel(cube(k, [0.; 3], 1.)?);
    let touching = Body::from_kernel(cube(k, [1., 0., 0.], 1.)?);
    let away = Body::from_kernel(cube(k, [5., 0., 0.], 1.)?);
    let nested = Body::from_kernel(cube(k, [0.25; 3], 0.5)?);
    let batch = first.meets_each(&[(&away, 0.1), (&touching, 1e-9), (&away, 5.), (&first, 1e-9), (&nested, 1e-9)])?;
    print!("ops-batch");
    for meets in batch {
        print!("\t{}", u8::from(meets));
    }
    println!();
    println!("ops-single\t{}\t{}", u8::from(first.meets(&first, 1e-9)?), u8::from(first.meets(&away, 0.1)?));

    for (name, a, b) in [("ops-gap", &first, &away), ("ops-gap-reversed", &away, &first),
        ("ops-gap-contained", &first, &nested)] {
        let gap = a.boundary_distance(b, 1e-6)?;
        let [p, q] = gap.witness.expect("finite gap witness");
        println!("{name}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            gap.lower, gap.upper, p[0], p[1], p[2], q[0], q[1], q[2]);
    }
    for (name, error) in [
        ("ops-batch-undecided", first.meets_each(&[(&touching, 1e-9), (&away, 4.), (&first, 1e-9)]).unwrap_err()),
        ("ops-distance-undecided", first.boundary_distance(&away, 1e-30).unwrap_err()),
    ] {
        let OpsError::ContactUndecided { other, lower, upper } = error else { panic!("{name}: {error}"); };
        println!("{name}\t{other}\t{lower:.17e}\t{upper:.17e}");
    }
    println!("ops-invalid\t{}\t{}", u8::from(first.meets(&away, 0.).is_err()),
        u8::from(first.boundary_distance(&away, f64::INFINITY).is_err()));
    Ok(())
}

fn disk_rim(k: &mut Kernel) -> Result<(), Box<dyn Error>> {
    let mut disk = create_planar_circle(k, Point3::ZERO, 1.)?;
    for (key, x, y, gap, tolerance) in [
        ("disk-rim-touch", 1., 0., 0., 1e-7),
        ("disk-rim-oblique", 0.6, 0.8, 0., 1e-7),
        ("disk-rim-gap", 1., 0., 0.125, 0.1),
    ] {
        let mut rectangle = create_plane(k, Point3::ZERO, 2., 2.)?;
        let transform = [
            [-y, x, 0., 0.], [0., 0., 1., 0.], [x, y, 0., 0.],
            [(1. + gap) * x + y, (1. + gap) * y - x, -1., 1.],
        ];
        transform_matrix(k, &mut rectangle, &transform, true)?;
        check(k, key, &mut disk, &mut rectangle, tolerance)?;
        if gap > 0. {
            distance(k, "disk-rim-distance", &mut disk, &mut rectangle)?;
        }
    }
    Ok(())
}

fn cube(k: &mut Kernel, origin: [f64; 3], size: f64) -> Result<Brep, Box<dyn Error>> {
    Ok(create_box(k, Point3::new(origin[0], origin[1], origin[2]), size, size, size)?)
}

fn check(k: &Kernel, key: &str, a: &mut Brep, b: &mut Brep, tolerance: f64) -> Result<(), Box<dyn Error>> {
    write(key, meets(k, a, b, tolerance)?);
    Ok(())
}

fn distance(k: &Kernel, key: &str, a: &mut Brep, b: &mut Brep) -> Result<(), Box<dyn Error>> {
    write(key, boundary_distance(k, a, b, 1e-6)?);
    Ok(())
}

fn write(key: &str, contact: Contact) {
    let verdict = match contact.verdict { Verdict::No => 0, Verdict::Yes => 1, Verdict::Undecided => 2 };
    let has_upper = contact.upper.is_finite();
    let upper = if has_upper { contact.upper } else { 0. };
    print!("{key}\t{verdict}\t{:.17e}\t{}\t{upper:.17e}", contact.lower, u8::from(has_upper));
    if let Some([a, b]) = contact.witness {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", a.x, a.y, a.z, b.x, b.y, b.z);
    }
    println!();
}
