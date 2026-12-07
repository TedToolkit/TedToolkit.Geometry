use solidcore::curve::{curve::Curve, from_parameters::from_parameters, geodesic_offset::{geodesic_offset, Side}};
use solidcore::error::SolidError;
use solidcore::geom::{extent1d::Extent1d, extent2d::Extent2d};
use solidcore::kernel::Kernel;
use solidcore::math::Vec3;
use solidcore::nurbs::{b_spline_curve::BSplineCurve, crv_fit::p1::ParamMethod};
use solidcore::primitive::api_primitives::{create_cylinder, create_plane, create_sphere};
use solidcore::surface::surface::{Surface, p4::NoObject, p5::DropPointOptions};
use solidcore::topology::Brep;
use solidcore_ops::{Body, curve::{OffsetSide, offset_on_surface}};
use solidcore_record::brep::Curve as RecordCurve;
use std::f64::consts::TAU;

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let plane = create_plane(&mut kernel, Vec3::ZERO, 20., 10.).unwrap();
    let cylinder = create_cylinder(&mut kernel, Vec3::ZERO, 5., 10.).unwrap();
    let sphere = create_sphere(&mut kernel, Vec3::ZERO, 10.).unwrap();
    let plane_face = face_of(&plane, |_, _| true);
    let cylinder_face = face_of(&cylinder, |surface, domain| {
        surface.drop_point::<NoObject>(&kernel, Vec3::new(5., 0., 5.), domain, &DropPointOptions::default())
            .is_ok_and(|foot| foot.success && foot.gap <= 1e-9)
    });
    let sphere_face = face_of(&sphere, |_, _| true);
    let line = through(5, |t| Vec3::new(2. + 16. * t, 5., 0.));
    let near_edge = through(5, |t| Vec3::new(2. + 16. * t, 9., 0.));
    let vertical = through(5, |t| Vec3::new(5., 0., 2. + 6. * t));
    let ring = through(65, |t| Vec3::new(5. * (TAU * t).cos(), 5. * (TAU * t).sin(), 5.));
    let equator = through(65, |t| Vec3::new(10. * (TAU * t).cos(), 10. * (TAU * t).sin(), 0.));
    for (name, face, guide, distance, tolerance) in [
        ("plane", &plane_face, &line, 3., 1e-6), ("plane-exit", &plane_face, &near_edge, 3., 1e-6),
        ("cylinder", &cylinder_face, &ring, 2., 1e-5), ("cylinder-seam", &cylinder_face, &vertical, 1., 1e-6),
        ("sphere", &sphere_face, &equator, 3., 1e-5),
    ] {
        for (suffix, side) in [("left", Side::Left), ("right", Side::Right)] {
            capture(&kernel, &format!("{name}-{suffix}"), face, guide, distance, side, tolerance);
        }
    }
    for (name, distance, tolerance) in [
        ("zero-distance", 0., 1e-6), ("negative-distance", -1., 1e-6), ("nan-distance", f64::NAN, 1e-6),
        ("zero-tolerance", 1., 0.), ("infinite-tolerance", 1., f64::INFINITY),
    ] {
        capture(&kernel, name, &plane_face, &line, distance, Side::Left, tolerance);
    }

    let (record, _) = Body::from_kernel(plane).to_record().unwrap();
    let guide = RecordCurve::Line { start: [2., 5., 0.], end: [18., 5., 0.] };
    let result = offset_on_surface(&guide, &record, 3., OffsetSide::Left, 1e-6).unwrap();
    let made = from_parameters(&kernel, &solidcore_convert::curve(&result.curve).unwrap(), [0., 1.]).unwrap();
    append_samples(&kernel, "ops-plane", vec![result.deviation], &made.curve, &made.interval);
}

fn face_of(body: &Brep, accept: impl Fn(&Surface, &Extent2d) -> bool) -> (Surface, Extent2d) {
    for &id in body.face_list() {
        let face = body.face(id).unwrap();
        if let Some(surface) = &face.surface {
            if accept(surface, &face.uv_domain) {
                return (surface.clone(), face.uv_domain);
            }
        }
    }
    panic!("no such face");
}

fn through(count: usize, position: impl Fn(f64) -> Vec3) -> Curve {
    let parameters: Vec<_> = (0..count).map(|i| i as f64 / (count - 1) as f64).collect();
    let points: Vec<_> = parameters.iter().copied().map(position).collect();
    Curve::from(BSplineCurve::create_interpolating_curve_with_params(
        ParamMethod::ChordLength, 3, 3, &points, &[], None, false, Some(&parameters),
    ).unwrap())
}

fn capture(kernel: &Kernel, name: &str, (surface, domain): &(Surface, Extent2d), guide: &Curve,
    distance: f64, side: Side, tolerance: f64) {
    match geodesic_offset(kernel, surface, domain, guide, &guide.natural_interval(), distance, side, tolerance) {
        Ok(result) => append_samples(kernel, name, vec![result.stations as f64, result.worst], &result.curve,
            &result.curve.natural_interval()),
        Err(SolidError::InvalidInput { .. }) => super::row(&format!("geodesic-offset-{name}"), [-1.]),
        Err(SolidError::NotConverged { .. }) => super::row(&format!("geodesic-offset-{name}"), [-2.]),
        Err(error) => panic!("{name}: {error}"),
    }
}

fn append_samples(kernel: &Kernel, name: &str, mut row: Vec<f64>, curve: &Curve, interval: &Extent1d) {
    for i in 0..=20 {
        let p = curve.evaluate_point(kernel, interval.evaluate(f64::from(i) / 20.)).unwrap();
        row.extend([p.x, p.y, p.z]);
    }
    super::row(&format!("geodesic-offset-{name}"), row);
}
