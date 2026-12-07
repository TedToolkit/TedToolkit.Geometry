use solidcore::{
    Kernel, Point3,
    intersect::point_class::{PointClassType, PointClassification},
    primitive::api_primitives::create_sphere,
    query::face::p1::{Point3dClassifyOptions, point_3d_classify},
    topology::{Brep as KernelBrep, FaceId, brep::validation::{CheckLevel, check_brep}},
};
#[path = "face_pole_fixture.rs"]
mod fixtures;
use fixtures::fixture;

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let mut values = Vec::new();
    for case in 0..6 {
        let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &fixture(case), true).unwrap();
        if case == 4 {
            let face = body.face(order.faces[0]).unwrap();
            let singular = face.surface.as_ref().unwrap().get_singularities(&kernel, true, false).unwrap();
            assert_eq!(singular.singular, 0);
            assert_ne!(singular.approx_singular, 0, "approximate boundary at face tolerance {}", face.tolerance);
        }
        observe(&mut kernel, &mut body, order.faces[0], &mut values);
    }
    let mut sphere = create_sphere(&mut kernel, Point3::ZERO, 2.).unwrap();
    let face = sphere.face_list()[0];
    observe(&mut kernel, &mut sphere, face, &mut values);
    super::row("brep-face-pole-validation", values);
}

fn observe(kernel: &mut Kernel, body: &mut KernelBrep, id: FaceId, values: &mut Vec<f64>) {
    let face = body.face(id).unwrap();
    let tolerance = face.tolerance;
    let singular = face.surface.as_ref().unwrap().get_singularities(kernel, true, false).unwrap();
    let mut placements = Vec::new();
    if singular.singular != 0 {
        for pole in singular.pole_points.unwrap().into_iter().filter(|p| !p.is_undef()) {
            let mut pc = PointClassification::new(tolerance);
            point_3d_classify(kernel, body, id, pole, tolerance, true, &mut pc, Point3dClassifyOptions::default()).unwrap();
            placements.push(match pc.point_class() {
                PointClassType::Vertex => 1., PointClassType::Edge => 2., PointClassType::Face => 3., _ => 0.,
            });
        }
    }
    let check = check_brep(kernel, body, CheckLevel::Level0).unwrap();
    assert!(check.assert_valid.is_some(), "pointer checks blocked the face check: {:?}", check.lines());
    let invalid = check.reports.reports().iter().any(|r| r.reporting_type == 16002 && r.test_index == 24 && !r.ok);
    assert_eq!(invalid, placements.iter().any(|p| *p >= 2.));
    values.extend([f64::from(invalid), f64::from(singular.approx_singular != 0), placements.len() as f64]);
    values.extend(placements.iter().copied());
}

