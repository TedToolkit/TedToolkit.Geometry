use solidcore::{Kernel, Point3, SolidError};
use solidcore::geom::extent2d::Extent2d;
use solidcore::nurbs::{b_spline_surface::BSplineSurface, b_spline_surface_n_lib::p2::OrientType,
    math::CPoint, srf_basic::Surface as NurbSurface};
use solidcore::query::face::p3::calculate_tight_bounding_box;
use solidcore::surface::surface::Surface;
use solidcore::topology::brep_constructor::BrepConstructor;
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    for (name, height, point_z) in [
        ("flat", 0.0, 0.0),
        ("bulged", 4.0, 0.0),
        ("positive-control-limit", 1e300, 0.0),
        ("negative-control-limit", -1e300, 0.0),
        ("vertex-limit", 0.0, -1e151),
    ] {
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let net = (0..3).map(|i| (0..3).map(|j| {
            CPoint::new(f64::from(i) / 2.0, f64::from(j) / 2.0,
                if i == 1 && j == 1 { height } else { 0.0 }, 1.0)
        }).collect()).collect();
        let spline = NurbSurface::new(net, 2, 2, knots.clone(), knots)?;
        let mut builder = BrepConstructor::new();
        builder.start_brep(&mut kernel, 2.0)?;
        builder.start_shell()?;
        let face = builder.start_face(OrientType::Same)?;
        builder.start_and_end_single_vertex_loop(Point3::new(0.0, 0.0, point_z))?;
        builder.set_face_surface(Surface::from(BSplineSurface::from_nurb(spline, false)),
            &Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0))?;
        builder.end_face()?;
        builder.end_shell(&mut kernel, false)?;
        let body = builder.end_brep()?;
        match calculate_tight_bounding_box(&kernel, &body, face) {
            Ok(bounds) => println!("{name}\t1\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}",
                bounds.min_at(0), bounds.min_at(1), bounds.min_at(2),
                bounds.max_at(0), bounds.max_at(1), bounds.max_at(2)),
            Err(SolidError::InvalidInput { reason, .. }) if reason.contains("HANG-29") => {
                println!("{name}\t0");
            }
            Err(error) => return Err(error.into()),
        }
    }
    Ok(())
}
