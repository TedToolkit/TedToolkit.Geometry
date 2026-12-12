use solidcore::{Kernel, Point3, primitive::api_primitives::create_planar_circle};
use solidcore_ops::{Body, boolean::{BooleanOp, boolean}, make_box, make_cylinder, make_sphere};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let b = make_box([0.; 3], [10., 20., 30.])?;
    let disk = Body::from_kernel(create_planar_circle(&mut Kernel::default(), Point3::ZERO, 2.)?);
    let blank = make_box([0.; 3], [10., 10., 10.])?;
    let cutter = make_cylinder([5., 5., -1.], 2., 12.)?;
    let bored = boolean(blank, cutter, BooleanOp::Subtract)?.ok_or("empty difference")?;
    let sphere = make_sphere([0.; 3], 2.)?;
    let x = [1., 0., 0.];
    let z = [0., 0., 1.];

    capture("box", &b, &[
        ("box-entry", [-5., 4., 6.], [2., 0., 0.]),
        ("box-exit", [5., 4., 6.], x),
        ("box-away", [15., 4., 6.], x),
        ("box-edge", [-5., -5., 4.], [1., 1., 0.]),
        ("box-corner", [-5., -5., -5.], [1., 1., 1.]),
        ("box-on-face", [0., 4., 6.], x),
        ("box-behind-zero", [0.5e-12, 4., 6.], x),
        ("box-behind", [0.01, 4., 6.], x),
    ])?;
    capture("disk", &disk, &[
        ("disk-top", [0.5, 0.5, 3.], [0., 0., -2.]),
        ("disk-bottom", [0.5, 0.5, -3.], z),
        ("disk-miss", [2.01, 0., -3.], z),
        ("disk-coplanar", [-3., 0.5, 0.], x),
        ("disk-rim", [0., 2., -3.], z),
    ])?;
    capture("bored", &bored, &[
        ("bore-through", [5., 5., -3.], z),
        ("bore-wall", [5., 5.5, 4.], x),
    ])?;
    capture("sphere", &sphere, &[
        ("sphere-transverse", [-3., 0.5, 0.2], x),
        ("sphere-pole", [0., 0., -3.], z),
        ("sphere-tangent", [-3., 2., 0.], x),
    ])?;
    Ok(())
}

type Case<'a> = (&'a str, [f64; 3], [f64; 3]);

fn capture(name: &str, body: &Body, cases: &[Case<'_>]) -> Result<(), Box<dyn std::error::Error>> {
    let (record, _) = body.to_record()?;
    println!("{name}\t{}", serde_json::to_string(&record)?);
    // The managed entry point receives this record. Reopen it so face order and
    // surface charts come from the same topology and geometry on both sides.
    let (body, order) = Body::from_record(&record, true)?;
    for &(key, origin, direction) in cases {
        print!("{key}");
        if let Some(hit) = body.face_hit_by_ray(&order, origin, direction)? {
            print!("\t{}\t{:.17}", hit.face, hit.distance);
            for value in hit.point.into_iter().chain(hit.uv) {
                print!("\t{value:.17}");
            }
        }
        println!();
    }
    Ok(())
}
