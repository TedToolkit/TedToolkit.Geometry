// Runs the pinned circular surface generator on synchronized sampled rails.

use std::error::Error;

use solidcore::{
    Kernel, Point2, Vec3,
    blend::{fillet_solver::p1::FilletSolverType, fillet_standard_solver::p1::CircularCrossSectionFsg},
    nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::{CPoint, NOW}},
    surface::surface::Surface,
};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let generator = CircularCrossSectionFsg { approximate_arcs: false, ..Default::default() };
    for (name, centers, radii) in [
        ("straight-skin", [[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]], [0.4, 0.4, 0.4]),
        ("bowed-skin", [[0., 0., 0.], [1., 0., 0.], [2., 1., 0.]], [0.4, 0.4, 0.4]),
        ("tip-start", [[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]], [0., 0.2, 0.4]),
        ("tip-end", [[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]], [0.4, 0.2, 0.]),
    ] {
        let make = |dy: f64, dz: f64| -> Result<BSplineCurve, Box<dyn Error>> {
            let controls = centers.into_iter().zip(radii).map(|([x,y,z], r)| CPoint::new(x, y + r*dy, z + r*dz, NOW)).collect();
            Ok(BSplineCurve::from_nurb(crv_basic::Curve::new(controls, 2, vec![0.,0.,0.,1.,1.,1.])?, 3, false))
        };
        let mut center = make(0.,0.)?;
        let mut first = make(1.,0.)?;
        let mut second = make(0.,1.)?;
        let surface = Surface::from(generator.create_surface(&kernel, 1e-7, FilletSolverType::ConstRadius,
            &mut center, &mut first, &mut second)?);
        print!("{name}");
        let domain = surface.natural_uv_domain_if_built();
        for along in [0., 0.2, 0.5, 0.8, 1.] {
            for across in [0., 0.25, 0.5, 0.75, 1.] {
                let uv = domain.evaluate(along, across);
                let p = surface.evaluate_point(&kernel, Point2::new(uv.x, uv.y))?;
                let Vec3 { x, y, z } = p;
                print!("\t{along:.17e}\t{across:.17e}\t{x:.17e}\t{y:.17e}\t{z:.17e}");
            }
        }
        println!();
    }
    Ok(())
}
