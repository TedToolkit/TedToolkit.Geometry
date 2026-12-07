use solidcore::blend::fillet_geom::p1::{FilStatus, FilletBrep, FilletGeom, FilletGeomType, FilletVertex};
use solidcore::blend::fillet_solver::p1::{compute_support_edge, RetainedRailOwnership};
use solidcore::geom::attribute::AttributeStore;
use solidcore::geom::extent2d::Extent2d;
use solidcore::geom::vector2d::Vec2;
use solidcore::nurbs::b_spline_curve::KnotType;
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use solidcore::surface::plane::Plane;
use solidcore::surface::surface::Surface;
use solidcore::topology::{edge, vertex};
use solidcore::{Kernel, Point3, Vec3};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "support edge reference worker panicked")??;
    Ok(())
}

fn capture() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let domain = Extent2d::from_bounds(-2., -2., 2., 2.);
    let yz = plane(Point3::ZERO, Vec3::Y, Vec3::Z, &domain);
    let zx = plane(Point3::ZERO, Vec3::Z, Vec3::X, &domain);
    let xy = plane(Point3::ZERO, Vec3::X, Vec3::Y, &domain);
    let x_at = |x| plane(Point3::new(x, 0., 0.), Vec3::Y, Vec3::Z, &domain);
    let z_at = |z| plane(Point3::new(0., 0., z), Vec3::X, Vec3::Y, &domain);
    let cap = quadratic([3., -5., 3.], true)?;
    let starts = Point3::new(0., 0., 0.3);
    for (key, first, second, end, start) in [
        ("line", yz.clone(), zx.clone(), xy.clone(), Vec3::Z),
        ("reverse", yz.clone(), zx.clone(), xy.clone(), -Vec3::Z),
        ("first-of-two", yz.clone(), zx.clone(), cap.clone(), starts),
        ("swapped-first-of-two", zx.clone(), yz.clone(), cap.clone(), starts),
        ("two-branches", yz.clone(), cap, zx.clone(), Point3::new(0., 0.6, 1.)),
        ("overlap", yz.clone(), zx.clone(),
            plane(Point3::ZERO, Vec3::Z, Vec3::X, &Extent2d::from_bounds(-0.4, -1., 0.8, 1.)), starts),
        ("curved", xy.clone(), quadratic([1., -1., 1.], false)?, x_at(0.5), Point3::new(-0.75, 0.140625, 0.)),
        ("contact-at-anchor", yz.clone(), zx.clone(), xy.clone(), Point3::ZERO),
        ("missing-cut", yz.clone(), zx.clone(), z_at(4.), Vec3::Z),
        ("off-start", yz.clone(), zx.clone(), xy.clone(), Point3::new(0.05, 0., 1.)),
        ("coincident", yz.clone(), yz.clone(), xy.clone(), Vec3::Z),
    ] {
        observe(&mut k, key, [first, second, end], start)?;
    }
    Ok(())
}

fn observe(k: &mut Kernel, key: &str, supports: [Surface; 3], anchor: Point3) -> Result<(), Box<dyn Error>> {
    let mut b = FilletBrep::new();
    let start = b.brep_mut().add_vertex(anchor)?;
    let end = b.brep_mut().add_vertex(anchor)?;
    let mut started = FilletVertex::new(k, None);
    started.set_status(FilStatus::Processed);
    b.insert_fillet_vertex(start, started);
    b.insert_fillet_vertex(end, FilletVertex::new(k, None));
    let rail = b.make_fillet_edge(Some(start), Some(end), None)?;
    let mut geoms = Vec::new();
    for surface in supports {
        let mut definition = FilletGeom::new(k, None, FilletGeomType::Default)?;
        definition.set_fillet_surface(Some(surface));
        geoms.push(b.add_geom(definition));
    }
    for (use_, g) in edge::edgeuses(b.brep(), rail, None, None)?.into_iter().zip(&geoms) {
        b.set_edgeuse_fillet_geom(use_, Some(*g))?;
    }
    let mut attrs = AttributeStore::default();
    let result = RetainedRailOwnership::with_context(k, &mut b, &mut attrs, |k, b, ownership|
        compute_support_edge(k, b, ownership, rail, geoms[2], 1e-6, 1e-3));
    if let Err(error) = result {
        if matches!(key, "missing-cut" | "off-start" | "coincident") {
            row(key, &[0.]);
            return Ok(());
        }
        return Err(format!("{key}: {error:?}").into());
    }
    let curve = edge::curve(b.brep(), rail)?.ok_or("missing rebuilt support edge")?;
    let range = curve.natural_interval();
    let mut samples = vec![1., f64::from(u8::from(b.fillet_vertex(end)?.is_processed()))];
    let limit = vertex::point(b.brep(), end)?;
    samples.extend([limit.x, limit.y, limit.z]);
    for i in 0..=8 {
        let point = curve.evaluate_point(k, range.evaluate(f64::from(i) / 8.))?;
        samples.extend([point.x, point.y, point.z]);
    }
    if key == "contact-at-anchor" {
        samples.extend([range.min(), range.max()]);
    }
    row(key, &samples);
    Ok(())
}

fn plane(origin: Point3, u: Vec3, v: Vec3, domain: &Extent2d) -> Surface {
    Plane::new(origin, u, v, Vec2::new(1., 1.), domain).into()
}

// For the cutter, x = z² - 1. For the curved support, y = x² / 4.
fn quadratic(x: [f64; 3], cutter: bool) -> solidcore::Result<Surface> {
    let mut controls = Vec::new();
    for (i, other) in [-2., 0., 2.].into_iter().enumerate() {
        for v in [-1., 1.] {
            let point = if cutter { Point3::new(x[i], v, other) } else { Point3::new(other, x[i], v) };
            controls.push(point);
        }
    }
    Ok(Surface::from(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 2, v_degree: 1, control_points: &controls, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[3, 3], v_multiplicities: &[2, 2], u_knots: &[-2., 2.], v_knots: &[-1., 1.],
        knot_type: KnotType::Unspecified, weights: None, uv_domain: None,
    })?))
}

fn row(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
