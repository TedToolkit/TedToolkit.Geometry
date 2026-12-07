use solidcore::{
    Kernel, Vec3,
    geom::{extent2d::Extent2d, vector2d::Vec2},
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::{cone::Cone, plane::Plane, sphere::Sphere, surface::{Surface, p2::TsectCurveType}},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let square = Extent2d::from_bounds(-1., -1., 1., 1.);
    let broad = Extent2d::from_bounds(-2., -2., 2., 2.);
    let unit = Extent2d::from_bounds(0., 0., 1., 1.);
    let flat = plane(0., &broad);
    let bowl = quadratic(-0.36)?;
    let stripe = Extent2d::from_bounds(0.15, -0.9, 0.3, 0.9);
    let cropped = plane(0., &stripe);
    record(&k, "pair-clipped-loop", (&bowl, &square), (&cropped, &stripe))?;
    record(&k, "pair-clipped-loop-reversed", (&cropped, &stripe), (&bowl, &square))?;
    let tangent = quadratic(0.)?;
    record(&k, "pair-touch", (&tangent, &square), (&flat, &broad))?;
    let saddle_net = [0.195,-0.105,-0.455,0.245];
    let saddle = spline(1, &[0.,0.,1.,1.], |i,j| [i as f64,j as f64,saddle_net[2*i+j]])?;
    record(&k, "pair-saddle", (&saddle, &unit), (&flat, &broad))?;
    let linear = [-2.,-2.,2.,2.];
    let level = spline(1, &linear, |i,j| [4. * i as f64 - 2.,4. * j as f64 - 2.,0.2])?;
    for (name, lo, hi) in [("pair-cylinder", 0., 360.), ("pair-cylinder-clipped", 15., 80.)] {
        let mut cylinder = Cone::new_cylinder_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 1., lo, hi, 1., false, false, false);
        cylinder.make_nurb(&k)?;
        let cylinder = Surface::from(cylinder);
        record(&k, name, (&level, &broad), (&cylinder, &cylinder.natural_uv_domain_if_built()))?;
    }
    let mut sphere = Sphere::new(&k, Vec3::ZERO, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(0., -90., 360., 90.), 1., Default::default())?;
    sphere.make_nurb(&k)?;
    let spherical = Surface::from(sphere);
    let upper = spline(1, &linear, |i,j| [4. * i as f64 - 2.,4. * j as f64 - 2.,1.])?;
    record(&k, "pair-sphere-pole", (&upper, &broad), (&spherical, &spherical.natural_uv_domain_if_built()))?;
    let w = 0.5_f64.sqrt();
    let control = [[1.,0.,1.], [1.,1.,w], [0.,1.,1.]];
    let cone_strip = control.iter().map(|&[x,y,w]| {
        vec![CPoint::new(0.,0.,0.,w), CPoint::new(x*w,y*w,w,w)]
    }).collect();
    let cone_strip = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(cone_strip, 2, 1,
        vec![0.,0.,0.,1.,1.,1.], vec![0.,0.,1.,1.])?, false));
    for (name, axis) in [("pair-collapsed-branch", Vec3::new(w,w,0.)), ("pair-collapsed-touch", Vec3::new(w,-w,0.))] {
        let slicing = Surface::from(Plane::new(Vec3::ZERO, axis, Vec3::Z, Vec2::new(1.,1.), &broad));
        record(&k, name, (&cone_strip, &unit), (&slicing, &broad))?;
    }
    Ok(())
}

fn plane(z: f64, domain: &Extent2d) -> Surface {
    Surface::from(Plane::new(Vec3::new(0.,0.,z), Vec3::X, Vec3::Y, Vec2::new(1.,1.), domain))
}

fn quadratic(z: f64) -> Result<Surface, Box<dyn Error>> {
    let q = [1., -1., 1.];
    spline(2, &[-1., -1., -1., 1., 1., 1.], |i, j| [i as f64 - 1., j as f64 - 1., z + q[i] + q[j]])
}

fn spline(p: usize, knots: &[f64], point: impl Fn(usize,usize)->[f64;3]) -> Result<Surface, Box<dyn Error>> {
    let data = (0..=p).map(|i| (0..=p).map(|j| {
        let [x,y,z] = point(i,j);
        CPoint::new(x,y,z,1.)
    }).collect()).collect();
    Ok(Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(data,p,p,knots.to_vec(),knots.to_vec())?,false)))
}

fn record(k: &Kernel, name: &str, a: (&Surface, &Extent2d), b: (&Surface, &Extent2d)) -> Result<(), Box<dyn Error>> {
    let result = solidcore_ssi::global_surface_intersect(k, a.0, a.1, b.0, b.1, Some(1e-6), Some(0.02))
        .map_err(|error| format!("{name}: {error}, {:?} and {:?}", a.0.natural_uv_domain_if_built(), b.0.natural_uv_domain_if_built()))?;
    let sections = &result.curves;
    let touches = sections.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
    print!("{name}\t{}\t{touches}\t{}", sections.curves_3d.len() - touches, result.vertices.len());
    for (i, curve) in sections.curves_3d.iter().enumerate() {
        let ty = sections.curve_types[i] as u32;
        print!("\t{ty}");
        let range = curve.natural_interval();
        for f in [0., 0.17, 0.4, 0.63, 0.84, 1.] {
            let at = range.min() + f * range.length();
            let p = curve.evaluate_point(k, at)?;
            let uv = sections.surface1_uv_curves[i].as_ref().map_or(Ok(Vec3::ZERO), |c| c.evaluate_point(k, at))?;
            let st = sections.surface2_uv_curves[i].as_ref().map_or(Ok(Vec3::ZERO), |c| c.evaluate_point(k, at))?;
            for value in [p.x,p.y,p.z,uv.x,uv.y,st.x,st.y] {
                print!("\t{value:.17e}");
            }
        }
    }
    for joint in &result.vertices {
        for value in [joint.x, joint.y, joint.z] {
            print!("\t{value:.17e}");
        }
    }
    println!();
    Ok(())
}
