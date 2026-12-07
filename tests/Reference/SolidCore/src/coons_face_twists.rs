use solidcore::{
    math::Point2,
    nurbs::{
        b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface,
        b_spline_surface_n_lib::p1::{COONS_FACE_BOTTOM, COONS_FACE_LEFT, COONS_FACE_RIGHT, COONS_FACE_TOP},
        crv_basic::Curve, math::{CPoint, NOW},
    },
};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let third = 1. / 3.;
    let along = |x, y, dx, dy| bezier([0., third, 2. * third, 1.].map(|s| (x + dx * s, y + dy * s, 0.)));
    let across_plane = || bezier([(1., 0., 0.); 4]);
    let across_blend = || bezier([(0., 1., 0.), (0., 1., third), (0., 1., third), (0., 1., 0.)]);
    for (name, faces) in [
        ("mean", 0),
        ("left-and-right", COONS_FACE_LEFT | COONS_FACE_RIGHT),
        ("bottom-and-top", COONS_FACE_BOTTOM | COONS_FACE_TOP),
        ("left-only", COONS_FACE_LEFT),
        ("left-and-top", COONS_FACE_LEFT | COONS_FACE_TOP),
        ("all-faces", COONS_FACE_LEFT | COONS_FACE_RIGHT | COONS_FACE_BOTTOM | COONS_FACE_TOP),
    ] {
        let mut boundaries = [along(0., 0., 0., 1.), along(1., 0., 0., 1.), along(0., 0., 1., 0.), along(0., 1., 1., 0.)];
        let mut fields = [across_plane(), across_plane(), across_blend(), across_blend()];
        let patch = BSplineSurface::create_coons_patch_on_faces(1e-6, false, &mut boundaries, &mut fields, faces)?;
        print!("{name}");
        for (u, v) in [(0., 0.25), (1., 0.75), (0.25, 0.), (0.75, 1.), (0.23, 0.67), (0., 0.75),
            (1., 0.25), (0.75, 0.), (0.25, 1.), (0., 0.), (0., 1.), (1., 0.), (1., 1.)] {
            let jet = patch.evaluate_simple(Point2::new(u, v), 1, 1, u == 1., v == 1., false)?;
            for d in [jet[0][0], jet[1][0], jet[0][1], jet[1][1]] {
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", d.x, d.y, d.z);
            }
        }
        println!();
    }
    Ok(())
}

fn bezier(points: [(f64, f64, f64); 4]) -> BSplineCurve {
    let points = points.into_iter().map(|(x, y, z)| CPoint::new(x, y, z, NOW)).collect();
    let curve = Curve::new(points, 3, vec![0., 0., 0., 0., 1., 1., 1., 1.]).unwrap();
    BSplineCurve::from_nurb(curve, 3, false)
}
