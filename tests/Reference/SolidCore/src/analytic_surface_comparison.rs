use solidcore::{
    Brep, EdgeId, Kernel, Point3, Vec3,
    geom::{axis2_placement::Axis2Placement, extent2d::Extent2d, extent3d::Extent3d},
    primitive::api_primitives::create_cylinder,
    query::{api_queries::{edge_closest_point, get_edges}, edge::radial_sector_classify_between},
    surface::{cone::Cone, sphere::Sphere, surface::Surface, torus::Torus},
    topology::{EdgeuseId, edge, edgeuse::p3::{BinormalOptions, evaluate_binormal_uv}},
};

pub(super) fn capture(k: &mut Kernel) {
    let region = Extent3d::from_points(Point3::new(-4., -4., -9.), Point3::new(4., 4., 9.));
    let common = 1e-5;
    let normal = Axis2Placement::IDENTITY;
    let reversed = Axis2Placement::new(Point3::new(0., 0., 4.), Vec3::X, -Vec3::Y);
    let base = cone(&normal, 3., 0.);
    compare("cylinder-reversed", &base, &cone(&reversed, 3., 0.), &region, common);
    compare("cylinder-radius", &base, &cone(&normal, 3.00004, 0.), &region, common);
    compare("cone-reversed", &cone(&normal, 4., 0.25), &cone(&reversed, 5., -0.25), &region, common);
    let below = Axis2Placement::new(Point3::new(0., 0., -8.), Vec3::X, Vec3::Y);
    compare("cone-double-nappe", &cone(&normal, 2., 0.5), &cone(&below, 2., -0.5), &region, common);
    compare("cone-slope", &cone(&normal, 3., 0.25), &cone(&normal, 3., 0.251), &region, common);
    let narrow = Extent3d::from_points(Point3::new(9.997, -0.012, -15.), Point3::new(10.003, 0.012, 15.));
    let wide = Extent3d::from_points(Point3::new(9., -0.5, -15.), Point3::new(11., 0.5, 15.));
    let moved = Axis2Placement::new(Point3::new(0.001, 0., 0.), Vec3::X, Vec3::Y);
    for (name, area) in [("cylinder-sliver", &narrow), ("cylinder-wider-box", &wide)] {
        compare(name, &cone(&normal, 10., 0.), &cone(&moved, 9.999, 0.), area, 1e-6);
    }
    let tilted = Axis2Placement::new(Point3::new(0., 0.1, 1000.), Vec3::X, Vec3::new(0., 1., -0.0001));
    let crossing = Extent3d::from_points(Point3::new(9.99999, -1e-4, -1e-4), Point3::new(10.00001, 1e-4, 1e-4));
    compare("cylinder-tilted-axis", &cone(&normal, 10., 0.), &cone(&tilted, 10., 0.), &crossing, 1e-6);

    let sphere = ball(k, Point3::ZERO, 2.);
    let tangent_ball = ball(k, Point3::new(0., 0., 0.1), 1.9);
    let cap = Extent3d::from_points(Point3::new(-2e-6, -2e-6, 1.999999), Point3::new(2e-6, 2e-6, 2.000001));
    compare("sphere-cap", &sphere, &tangent_ball, &cap, 1e-6);
    compare("sphere-full-box", &sphere, &tangent_ball, &region, 1e-6);
    compare("sphere-torus-zero", &sphere, &torus(k, &normal, 0., 2.), &region, common);
    compare("sphere-ring", &sphere, &torus(k, &normal, 5., 2.), &region, common);
    let torus_reversed = Axis2Placement::new(Point3::ZERO, Vec3::Y, Vec3::X);
    let axial = Axis2Placement::new(Point3::new(0., 0., 2e-5), Vec3::X, Vec3::Y);
    let ring = torus(k, &normal, 5., 2.);
    compare("torus-reversed", &ring, &torus(k, &torus_reversed, 5., 2.), &region, common);
    compare("torus-axial-shift", &ring, &torus(k, &axial, 5., 2.), &region, common);
    compare("torus-degenerate-mix", &ring, &torus(k, &normal, 0., 2.), &region, common);
    compare("mixed-families", &base, &sphere, &region, common);

    classify_cylinders(k);
}

fn compare(name: &str, a: &Surface, b: &Surface, region: &Extent3d, tolerance: f64) {
    let answer = [a.same_analytic_surface(b, tolerance, region), b.same_analytic_surface(a, tolerance, region)];
    crate::row(&format!("analytic-support-{name}"), answer.map(|r| r.map_or(-1., |v| f64::from(u8::from(v)))));
}

fn cone(frame: &Axis2Placement, radius: f64, slope: f64) -> Surface {
    Surface::from(Cone::new_bounded(frame.origin(), frame.x_axis(), frame.y_axis(), radius,
        radius + 2. * slope, 0., 360., 2., false, false, true))
}

fn ball(k: &Kernel, center: Point3, radius: f64) -> Surface {
    Surface::from(Sphere::new(k, center, Vec3::X, Vec3::Y, Extent2d::from_bounds(0., -90., 360., 90.),
        radius, Default::default()).unwrap())
}

fn torus(k: &Kernel, frame: &Axis2Placement, major: f64, minor: f64) -> Surface {
    Surface::from(Torus::new(k, frame.origin(), frame.x_axis(), frame.y_axis(), Extent2d::from_bounds(0., 0., 360., 360.),
        major, minor, Default::default()).unwrap())
}

fn classify_cylinders(k: &mut Kernel) {
    let point = Point3::new(3., 0., 3.5);
    let mut body = create_cylinder(k, Point3::ZERO, 3., 7.).unwrap();
    let (sector_edge, sector_use) = cylinder_side(k, &mut body, point);
    edge::set_tolerance(&mut body, sector_edge, 1e-4, true, true).unwrap();
    for (name, radius) in [("same", 3.), ("inner", 1.5), ("outer", 6.)] {
        let mut candidate = create_cylinder(k, Point3::new(3. - radius, 0., 0.), radius, 7.).unwrap();
        let (candidate_edge, candidate_use) = cylinder_side(k, &mut candidate, point);
        edge::set_tolerance(&mut candidate, candidate_edge, 1e-4, true, true).unwrap();
        let answer = radial_sector_classify_between(k, &mut body, sector_edge, 0.5, sector_use,
            Some(&mut candidate), candidate_use).unwrap();
        crate::row(&format!("radial-analytic-cylinder-{name}"), [answer.code() as f64]);
    }
}

fn cylinder_side(k: &Kernel, body: &mut Brep, point: Point3) -> (EdgeId, EdgeuseId) {
    let edge = get_edges(body).unwrap().into_iter().filter_map(|edge| edge_closest_point(k, body, edge, point)
        .ok().map(|contact| (edge, contact.closest.distance))).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap().0;
    let parameter = body.edge(edge).unwrap().interval.mid();
    let use_ = edge::edgeuses(body, edge, None, None).unwrap().into_iter().find(|&use_| {
        let side = super::eu::faceuse(body, use_).unwrap().unwrap();
        let region = super::eu::faceuse_region(body, side).unwrap().unwrap();
        body.region(region).unwrap().is_void() == 0 &&
            evaluate_binormal_uv(k, body, use_, parameter, false, &BinormalOptions::default()).unwrap().eval.binormal.y > 0.9
    }).unwrap();
    (edge, use_)
}
