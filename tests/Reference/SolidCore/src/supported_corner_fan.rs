use solidcore::{
    Kernel,
    math::{Point2, Point3},
    nurbs::{
        b_spline_curve::BSplineCurve,
        b_spline_surface::BSplineSurface,
        b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType},
        crv_basic::Curve as CurveNet,
        math::{CPoint, NOW},
        srf_basic::Surface as SurfaceNet,
    },
    surface::surface::Surface,
};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let kernel = Kernel::default();
    let vertices = [(0.12, 0.), (0.77, 0.), (0.9, 0.48), (0.68, 0.79), (0.24, 0.75)];
    for (name, amplitude, alternate, reverse) in [
        ("planar", 0., false, false),
        ("saddle", 0.08, false, false),
        ("mixed-support-senses", 0.08, true, false),
        ("reversed-edge-storage", 0.08, false, true),
    ] {
        let forward = support(amplitude, false)?;
        let opposite = support(amplitude, true)?;
        let mut supports = Vec::new();
        let mut curves = Vec::new();
        let mut parameters = Vec::new();
        let mut orientations = Vec::new();
        for (i, &(x, y)) in vertices.iter().enumerate() {
            let (u, v) = vertices[(i + 1) % vertices.len()];
            let flipped = alternate && i % 2 == 1;
            let ux = |t| if flipped { 1. - t } else { t };
            let z0 = amplitude * x * y;
            let z2 = amplitude * u * v;
            let z1 = 0.5 * amplitude * (x * v + u * y);
            let mut points = [CPoint::new(x, y, z0, NOW), CPoint::new(0.5 * (x + u), 0.5 * (y + v), z1, NOW),
                CPoint::new(u, v, z2, NOW)];
            let mut uv = [Point3::new(ux(x), y, 0.), Point3::new(ux(u), v, 0.)];
            let orientation = if reverse && i % 2 == 0 {
                points.reverse();
                uv.reverse();
                OrientType::Opposite
            } else {
                OrientType::Same
            };
            let curve = CurveNet::new(points.to_vec(), 2, vec![0., 0., 0., 1., 1., 1.])?;
            curves.push(BSplineCurve::from_nurb(curve, 3, false));
            parameters.push(Some(BSplineCurve::create_line_segment(2, uv[0], uv[1])?));
            orientations.push(orientation);
            supports.push(Some(BlendNeighbour { surface: if flipped { &opposite } else { &forward } }));
        }
        let patches = BSplineSurface::create_corner_blend(&kernel, &curves, &orientations, &parameters, &supports, 1e-6, 0.007, false)?;
        if patches.len() != vertices.len() {
            return Err("expected a patch for each boundary vertex".into());
        }
        for (i, patch) in patches.iter().enumerate() {
            let net = patch.control_point_net()?;
            let domain = patch.natural_uv_domain();
            let (min, max) = (domain.min(), domain.max());
            print!("{name}-{i}\t{}\t{}", net.u_count, net.v_count);
            for (s, t) in [(0., 0.), (0.27, 0.36), (0.76, 0.61), (1., 0.), (0., 1.), (1., 1.)] {
                let uv = Point2::new(min.x + s * (max.x - min.x), min.y + t * (max.y - min.y));
                let point = patch.evaluate_simple(uv, 0, 0, s < 1., t < 1., false)?[0][0];
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
            }
            println!();
        }
    }
    Ok(())
}

fn support(amplitude: f64, flip: bool) -> Result<Surface, Box<dyn std::error::Error>> {
    let x = if flip { [1., 0.] } else { [0., 1.] };
    let points = x.into_iter().map(|x| [0., 1.].into_iter()
        .map(|y| CPoint::new(x, y, amplitude * x * y, NOW)).collect()).collect();
    let net = SurfaceNet::new(points, 1, 1, vec![0., 0., 1., 1.], vec![0., 0., 1., 1.])?;
    Ok(Surface::from(BSplineSurface::from_nurb(net, false)))
}
