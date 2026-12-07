use solidcore::{
    Kernel, Vec2, Vec3, Brep,
    blend::fillet_executive::api::create_face_from_surface,
    boolean::api_brep::{boolean_difference, boolean_merge},
    geom::extent2d::Extent2d,
    primitive::api_primitives::{create_box, create_plane, create_sphere},
    surface::{plane::Plane, surface::Surface},
};
use solidcore_ops::{Body, Error, session, stitch::{gather, open_edges, sew, stitch}};
use std::error::Error as StdError;

pub fn run() -> Result<(), Box<dyn StdError>> {
    session::set_thread_fixes(solidcore::kernel::UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let x = Vec3::X;
    let y = Vec3::Y;
    let z = Vec3::Z;
    let first = Body::from_kernel(create_plane(&mut k, Vec3::ZERO, 1., 1.)?);
    let next = Body::from_kernel(create_plane(&mut k, x, 1., 1.)?);
    let gap = Body::from_kernel(create_plane(&mut k, Vec3::new(1.0001, 0., 0.), 1., 1.)?);
    let gathered = gather(&[&first, &next, &first])?;
    summarize("gather", &gathered, false)?;
    for (key, second) in [("pair", &next), ("over-gap", &gap)] {
        let sewn = sew(&[&first, second], 0.000075)?;
        assert_eq!(sewn.open_edges, open_edges(&sewn.body)?);
        summarize(key, &sewn.body, sewn.closed)?;
    }

    for (key, partition) in [("cap", None), ("partition-cap", Some((Vec3::new(3., 3., 3.), 4.))),
        ("neighbor-cap", Some((Vec3::new(10., 0., 0.), 10.)))] {
        let mut b = create_box(&mut k, Vec3::ZERO, 10., 10., 10.)?;
        if let Some((origin, size)) = partition {
            let other = create_box(&mut k, origin, size, size, size)?;
            b = boolean_merge(&mut k, b, other)?;
        }
        add_cap(&mut k, &mut b)?;
        let (result, closed) = stitch(Body::from_kernel(b), 1e-6)?;
        summarize(key, &result, closed)?;
    }

    let a = create_box(&mut k, Vec3::ZERO, 10., 10., 10.)?;
    let pocket = create_box(&mut k, Vec3::new(3., 3., 5.), 4., 4., 6.)?;
    let mut b = boolean_difference(&mut k, a, pocket)?;
    add(&mut k, &mut b, Vec3::new(3., 3., 10.), x, y, [4., 4.])?;
    let (result, closed) = stitch(Body::from_kernel(b), 1e-6)?;
    summarize("lid", &result, closed)?;

    let mut exterior = create_box(&mut k, Vec3::ZERO, 10., 10., 10.)?;
    add(&mut k, &mut exterior, Vec3::new(0., 0., 10.), y, -x, [10., 3.])?;
    let (result, closed) = stitch(Body::from_kernel(exterior), 1e-6)?;
    summarize("fin", &result, closed)?;

    let mut interior = create_box(&mut k, Vec3::ZERO, 10., 10., 10.)?;
    let down = (x - z) * std::f64::consts::FRAC_1_SQRT_2;
    add(&mut k, &mut interior, Vec3::new(0., 0., 10.), y, down, [10., 3.])?;
    let refusal = stitch(Body::from_kernel(interior), 1e-6).unwrap_err();
    println!("interior\t{}", u8::from(matches!(refusal, Error::Unsupported(_))));

    let sphere = Body::from_kernel(create_sphere(&mut k, Vec3::ZERO, 2.)?);
    indices("sphere-open", &open_edges(&sphere)?);
    println!("invalid\t{}\t{}", u8::from(gather(&[]).is_err()), u8::from(sew(&[&first], 0.).is_err()));
    Ok(())
}

fn add_cap(k: &mut Kernel, body: &mut Brep) -> solidcore::Result<()> {
    let x = Vec3::X;
    let y = Vec3::Y;
    let z = Vec3::Z;
    for (origin, u, v, size) in [
        (Vec3::new(0., 0., 10.), x, z, [10., 5.]), (Vec3::new(0., 10., 10.), x, z, [10., 5.]),
        (Vec3::new(0., 0., 10.), y, z, [10., 5.]), (Vec3::new(10., 0., 10.), y, z, [10., 5.]),
        (Vec3::new(0., 0., 15.), x, y, [10., 10.]),
    ] {
        add(k, body, origin, u, v, size)?;
    }
    Ok(())
}

fn add(k: &mut Kernel, body: &mut Brep, origin: Vec3, u: Vec3, v: Vec3, [width, height]: [f64; 2]) -> solidcore::Result<()> {
    let plane = Plane::new(origin, u, v, Vec2::new(1., 1.), &Extent2d::from_bounds(0., 0., width, height));
    create_face_from_surface(k, body, &Surface::from(plane)).inspect_err(|_| eprintln!("stitch fixture plane {origin:?} {u:?} {v:?}"))?;
    body.refresh_cached_topology();
    Ok(())
}

fn indices(name: &str, ids: &[usize]) {
    print!("{name}\t{}", ids.len());
    for index in ids { print!("\t{index}"); }
    println!();
}

fn summarize(name: &str, b: &Body, closed: bool) -> Result<(), Box<dyn StdError>> {
    let [faces, edges, vertices] = b.counts()?;
    let regions = {
        let held = b.kernel();
        held.regions().iter().filter(|(id, region)| Some(*id) != held.infinite_region() && region.is_void == 0).count()
    };
    let volume = match b.volume(1e-8) {
        Ok(volume) => volume,
        Err(Error::Unsupported(_)) if name.ends_with("-cap") => -1.,
        Err(error) => return Err(error.into()),
    };
    println!("{name}\t{}\t{faces}\t{edges}\t{vertices}\t{regions}\t{volume:.17e}", u8::from(closed));
    match open_edges(b) {
        Ok(edges) => indices(&format!("{name}-open"), &edges),
        Err(Error::Unsupported(_)) if name.ends_with("-cap") => println!("{name}-open\t-1"),
        Err(error) => return Err(error.into()),
    }
    Ok(())
}
