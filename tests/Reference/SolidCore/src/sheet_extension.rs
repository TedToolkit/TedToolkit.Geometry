use solidcore::{Kernel, Vec3};
use solidcore::geom::{axis2_placement::Axis2Placement, extent2d::Extent2d};
use solidcore::nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic};
use solidcore::primitive::api_primitives::create_plane;
use solidcore::surface::{cone::Cone, sphere::{Sphere, SphereOptions}, surface::Surface};
use solidcore::topology::brep::sheet::{sheet_of, sheet_on};
use solidcore::topology::Brep;
use solidcore_ops::{Body, Error, extend::{Continuation, extend_sheet}};
use std::{error::Error as StdError, f64::consts::PI};

pub fn run() -> Result<(), Box<dyn StdError>> {
    let mut k = Kernel::default();
    sample("plane", create_plane(&mut k, Vec3::ZERO, 9., 8.)?, [3., 8., 0.], 5., Continuation::Curvature)?;
    use solidcore_ops::sweep::{Curve, loft};
    let flat = || loft(&[vec![Curve::Line { start: [10., 0., 0.], end: [0.; 3] }],
        vec![Curve::Arc { center: [5., 5., 0.], axis: [0., 0., 1.], reference: [1., 0., 0.], radius: 5., start: 0., end: PI }]], 1, false);
    for (name, point) in [("plane-merged-left", [2.5, 0., 0.]), ("plane-merged-right", [7.5, 0., 0.]),
                         ("plane-merged-seam", [5., 5., 0.])] {
        sample_body(name, flat()?, point, 5., Continuation::Natural)?;
    }
    let p = Axis2Placement::new(Vec3::ZERO, Vec3::X, Vec3::Y);
    let cylinder = |k: &mut Kernel, end: f64| -> Result<Brep, Box<dyn StdError>> {
        let mut c = Cone::create_canonical(k, &p, 10., 10., 20., false, false)?;
        c.adjust_step_uv_domain(k, &Extent2d::from_bounds(0., 0., end, 20.))?;
        Ok(sheet_on(k, Surface::from(c), 1e-6)?.0)
    };
    let diagonal = 10. * std::f64::consts::FRAC_1_SQRT_2;
    let rim = [diagonal, diagonal, 20.];
    let side = [0., 10., 10.];
    sample("cylinder-height", cylinder(&mut k, 90.)?, rim, 5., Continuation::Natural)?;
    sample("cylinder-sweep", cylinder(&mut k, 90.)?, side, 3., Continuation::Natural)?;
    sample("cylinder-tangent", cylinder(&mut k, 90.)?, side, 3., Continuation::Tangent)?;
    sample("cylinder-curvature", cylinder(&mut k, 90.)?, side, 3., Continuation::Curvature)?;
    sample("cylinder-too-far", cylinder(&mut k, 90.)?, side, 51., Continuation::Natural)?;
    sample("cylinder-full", cylinder(&mut k, 360.)?, [-10., 0., 20.], 5., Continuation::Natural)?;

    fn spherical(k: &mut Kernel) -> Result<Brep, Box<dyn StdError>> {
        let s = Sphere::new(k, Vec3::ZERO, Vec3::X, Vec3::Y, Extent2d::from_bounds(0., -30., 90., 30.), 2.,
            SphereOptions { swap_uv: false, inside_out: false, circle_nurb: None })?;
        Ok(sheet_on(k, Surface::from(s), 1e-6)?.0)
    }
    let x = (PI / 6.).cos() * 2. * std::f64::consts::FRAC_1_SQRT_2;
    let latitude = [x, x, 1.];
    sample("sphere-pole", spherical(&mut k)?, latitude, 2. * PI / 3., Continuation::Natural)?;
    sample("sphere-too-far", spherical(&mut k)?, latitude, 3., Continuation::Natural)?;
    let thick_sphere = spherical(&mut k)?;
    sphere_thickness(&k, thick_sphere, latitude)?;
    grid_cases(&mut k)?;
    mixed_cases()?;

    for (name, distance, mode) in [("spline-natural", 0.4, Continuation::Natural), ("spline-tangent", 0.4, Continuation::Tangent),
        ("spline-curvature", 0.4, Continuation::Curvature), ("spline-too-small", 1e-12, Continuation::Natural)] {
        let controls = [(0., 0.), (1., 0.), (2., 1.)].into_iter().map(|(x, z)|
            vec![CPoint::new(x, 0., z, NOW), CPoint::new(x, 3., z, NOW)]).collect();
        let s = srf_basic::Surface::new(controls, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?;
        let surface = Surface::from(BSplineSurface::from_nurb(s, false));
        sample(name, sheet_on(&mut k, surface, 1e-6)?.0, [2., 1.5, 1.], distance, mode)?;
    }
    Ok(())
}

fn grid_cases(k: &mut Kernel) -> Result<(), Box<dyn StdError>> {
    use solidcore_ops::sweep::{Curve, loft};
    use std::f64::consts::FRAC_1_SQRT_2 as W;
    let quarter = |a: [f64; 2], b: [f64; 2], c: [f64; 2], z: f64| Curve::Nurbs {
        degree: 2, points: vec![[a[0], a[1], z, 1.], [b[0], b[1], z, W], [c[0], c[1], z, 1.]],
        knots: vec![0., 0., 0., 1., 1., 1.],
    };
    let arch = |z| vec![quarter([5., 0.], [5., 5.], [0., 5.], z), quarter([0., 5.], [-3., 5.], [-3., 2.], z)];
    for (name, at) in [("grid-arch-left", [5. * W, 5. * W, 10.]), ("grid-arch-right", [-3. * W, 2. + 3. * W, 10.]),
                       ("grid-inner-seam", [0., 5., 5.])] {
        sample_body(name, loft(&[arch(0.), arch(10.)], 1, false)?, at, 5., Continuation::Natural)?;
    }
    for (name, u, v, distance, mode) in [
        ("grid-rate-left", 0.25, 1., 1., Continuation::Natural),
        ("grid-rate-right", 0.75, 1., 1., Continuation::Tangent),
        ("grid-rate-low", 0.75, 0., 1., Continuation::Curvature),
        ("grid-rate-tiny", 0.25, 1., 1e-12, Continuation::Natural),
    ] {
        let controls = [(0., 0., 2.), (2., 0., 3.), (4., 2., 4.)].into_iter()
            .map(|(x, z, speed)| vec![CPoint::new(x, 0., z, NOW), CPoint::new(x, speed, z, NOW)]).collect();
        let s = srf_basic::Surface::new(controls, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?;
        let sheet = sheet_of(k, Surface::from(BSplineSurface::from_nurb(s, false)), &[0.5], &[0.5], 1e-6)?.0;
        sample(name, sheet, [4. * u, (2. + 2. * u) * v, 2. * u * u], distance, mode)?;
    }
    Ok(())
}

fn mixed_cases() -> Result<(), Box<dyn StdError>> {
    use solidcore_ops::sweep::{Curve, loft};
    let section = |z, x, r| {
        let line = |start, end| Curve::Line { start, end };
        vec![line([x + r, -5., z], [x + r, 0., z]),
            Curve::Arc { center: [x, 0., z], axis: [0., 0., 1.], reference: [1., 0., 0.], radius: r, start: 0., end: PI },
            line([x - r, 0., z], [x - r, -5., z])]
    };
    for (name, pick, distance, how, taper) in [
        ("mixed-arc", [0., 5., 10.], 5., Continuation::Natural, false),
        ("mixed-right", [5., -2.5, 10.], 5., Continuation::Natural, false),
        ("mixed-left", [-5., -2.5, 10.], 5., Continuation::Tangent, false),
        ("mixed-bottom", [0., 5., 0.], 3., Continuation::Curvature, false),
        ("mixed-taper", [2., 6., 10.], 5., Continuation::Natural, true),
        ("mixed-outer", [5., -5., 5.], 5., Continuation::Natural, false),
        ("mixed-seam", [5., 0., 5.], 5., Continuation::Natural, false),
        ("mixed-tiny", [0., 5., 10.], 1e-12, Continuation::Natural, false),
    ] {
        let last = if taper { section(10., 2., 6.) } else { section(10., 0., 5.) };
        sample_body(name, loft(&[section(0., 0., 5.), last], 1, false)?, pick, distance, how)?;
    }
    Ok(())
}

fn sphere_thickness(k: &Kernel, source: Brep, latitude: [f64; 3]) -> Result<(), Box<dyn StdError>> {
    use solidcore::geom::attribute::{AttributeStore, ObjectKey};
    use solidcore::mass::integrator::properties::{brep_properties, MassPropertyBehavior, PropertyAttributes};
    let body = Body::from_kernel(source);
    let (_, order) = body.to_record()?;
    let edge = edge_at(&body, &order, latitude)?;
    let output = extend_sheet(&body, &order, edge, 2. * PI / 3., Continuation::Natural)?;
    let mut grown = output.kernel();
    let store = AttributeStore::default();
    let attributes = PropertyAttributes { store: &store, key_of: &|_| ObjectKey(0) };
    let mut volume = [0.; 2];
    for (i, thickness) in [1., 5.].into_iter().enumerate() {
        let behavior = MassPropertyBehavior { face_thickness: thickness, face_volume: 1, ..Default::default() };
        volume[i] = brep_properties(k, &mut grown, 1e-7, Vec3::ZERO, behavior, &attributes)?.volume;
    }
    println!("sphere-pole-thickness\t{:.17e}\t{:.17e}", volume[0], volume[1]);
    Ok(())
}

fn sample(name: &str, source: Brep, point: [f64; 3], distance: f64, mode: Continuation) -> Result<(), Box<dyn StdError>> {
    sample_body(name, Body::from_kernel(source), point, distance, mode)
}

fn sample_body(name: &str, body: Body, point: [f64; 3], distance: f64, mode: Continuation) -> Result<(), Box<dyn StdError>> {
    let (_, order) = body.to_record()?;
    let edge = edge_at(&body, &order, point)?;
    let output = match extend_sheet(&body, &order, edge, distance, mode) {
        Ok(result) => result,
        Err(Error::TooFar { largest }) => { println!("{name}\t2\t{:.17e}", largest.unwrap_or(-1.)); return Ok(()); }
        Err(Error::NoEffect) => { println!("{name}\t3"); return Ok(()); }
        Err(failure) => { eprintln!("{name}: {failure:?}"); println!("{name}\t0"); return Ok(()); }
    };
    let (record, _) = output.to_record()?;
    let area = output.area(1e-7)?;
    let loops = record.faces[0].loops.len();
    print!("{name}\t1\t{}\t{}\t{}\t{loops}\t{area:.17e}", record.vertices.len(), record.edges.len(), record.faces.len());
    let mut bounds = [f64::INFINITY; 6];
    bounds[3..].fill(f64::NEG_INFINITY);
    for v in &record.vertices {
        for i in 0..3 {
            bounds[i] = bounds[i].min(v.point[i]);
            bounds[i + 3] = bounds[i + 3].max(v.point[i]);
        }
    }
    for v in bounds { print!("\t{v:.17e}"); }
    println!();
    Ok(())
}

fn edge_at(body: &Body, order: &solidcore_ops::Order, point: [f64; 3]) -> Result<usize, Box<dyn StdError>> {
    (0..order.edges.len()).filter_map(|i| body.edge_closest_point(order, i, point).ok().flatten().map(|p| (i, p.distance)))
        .min_by(|a, b| a.1.total_cmp(&b.1)).filter(|(_, d)| *d < 1e-6).map(|(i, _)| i).ok_or_else(|| "Missing selected side".into())
}
