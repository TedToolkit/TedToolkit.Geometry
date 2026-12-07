use solidcore::{
    Kernel, Vec3,
    blend::fillet_section::{
        certificate::{EndContinuation, nurbs_partials_over_box_ending},
        station::{Nurbs, as_b_spline},
    },
    curve::curve::Curve,
    geom::extent2d::Extent2d,
    math::Point3,
    nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
    surface::{cone::Cone, surf_of_extrusion::SurfOfExtrusion, surface::Surface},
};

fn main() {
    support_end_cases(&Kernel::default());
}

fn point(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

// Replays the generator and apex cases in blend/fillet_section/certificate.rs.
fn support_end_cases(k: &Kernel) {
    let mut cylinder = Cone::new_cylinder_bounded(
        Vec3::ZERO, Vec3::X, Vec3::Y, 3., 0., 360., 4., false, false, false,
    );
    cylinder.make_nurb(k).unwrap();
    let cylinder = Surface::from(cylinder);
    let cylinder_net = Nurbs::of(&as_b_spline(k, &cylinder).unwrap().unwrap()).unwrap();
    let mut cone = Cone::new_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 5., 3., 0., 360., 4., false, false, false);
    cone.make_nurb(k).unwrap();
    let cone = Surface::from(cone);
    let cone_net = Nurbs::of(&as_b_spline(k, &cone).unwrap().unwrap()).unwrap();
    let profile = BSplineCurve::create_canonical(&CanonicalData {
        dim: 3, degree: 2, control_points: &[point(0., 0., 0.), point(1., 1., 0.), point(2., 0., 0.)],
        form: BSplineCurveForm::Unspecified, knot_multiplicities: &[3, 3], knots: &[0., 1.],
        knot_type: KnotType::Unspecified, weights: None, trim: None,
    }).unwrap();
    let extruded = Surface::from(SurfOfExtrusion::new(k, Curve::from(profile), Vec3::ZERO, Vec3::Z,
        Extent2d::from_bounds(0., 0., 1., 4.), true).unwrap());
    let extrusion_net = Nurbs::of(&as_b_spline(k, &extruded).unwrap().unwrap()).unwrap();
    let check = |n: &Nurbs, ends, u: [f64; 2], v: [f64; 2]| {
        let axis = |knots: &[f64], p, count, t| knots[p] + t * (knots[count] - knots[p]);
        let [ua, ub] = u.map(|t| axis(&n.u, n.p, n.nu, t));
        let [va, vb] = v.map(|t| axis(&n.v, n.q, n.nv, t));
        u8::from(nurbs_partials_over_box_ending(n, ends, ua, ub, va, vb, 1, 2).is_ok())
    };
    let ends = EndContinuation::of(&cylinder);
    let cylinder_axial = check(&cylinder_net, ends, [0.3, 0.3], [0.99, 1.02]);
    let cylinder_angular = check(&cylinder_net, ends, [0.99, 1.02], [0.3, 0.3]);
    let cylinder_free = check(&cylinder_net, EndContinuation::default(), [0.3, 0.3], [0.99, 1.02]);
    println!("support-cylinder-ends\t{cylinder_axial}\t{cylinder_angular}\t{cylinder_free}");
    let ends = EndContinuation::of(&cone);
    let before = check(&cone_net, ends, [0.3, 0.3], [1.25, 1.50]);
    let across = check(&cone_net, ends, [0.3, 0.3], [2.4, 2.6]);
    let beyond = check(&cone_net, ends, [0.3, 0.3], [2.75, 3.0]);
    println!("support-cone-ends\t{before}\t{across}\t{beyond}");
    let ends = EndContinuation::of(&extruded);
    let along = check(&extrusion_net, ends, [0.99, 1.02], [0.3, 0.3]);
    let across = check(&extrusion_net, ends, [0.3, 0.3], [0.99, 1.02]);
    println!("support-extrusion-ends\t{along}\t{across}");
}
