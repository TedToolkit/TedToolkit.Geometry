use solidcore::{Brep, Kernel, Vec3, boolean::api_brep::{Boolean2dOutcome, boolean_2d}, geom::extent2d::Extent2d, math::Vec2,
    primitive::primitive_creation::p1::Boolean2d, surface::{plane::Plane, surface::Surface}, topology::brep::sheet::sheet_on};
use solidcore_ops::{Body, make_box, split::{Tool, split_body, split_body_by_sheet, split_faces}};
use solidcore_record::brep::{Frame, Surface as SurfaceRecord};

pub(super) fn run() {
    let body = make_box([0.; 3], [10.; 3]).unwrap();
    let (_, order) = body.to_record().unwrap();
    let cylinder = Tool {
        surface: SurfaceRecord::Cylinder { frame: Frame { origin: [5., 5., 0.], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] }, radius: 3. },
        domain: [[0., std::f64::consts::TAU], [-1., 11.]],
    };
    for (key, tools) in [("plane", vec![plane(5., 11.)]), ("two-planes", vec![plane(3., 11.), plane(7., 11.)]),
        ("cylinder", vec![cylinder]), ("miss", vec![plane(20., 11.)])] {
        let result = split_faces(&body, &order, &[0, 1, 2, 3, 4, 5], &tools).unwrap_or_else(|e| panic!("{key}: {e:?}"));
        face_row(key, result);
    }

    let mut kernel = Kernel::default();
    let sheet = make_sheet(&mut kernel, Vec3::ZERO, Vec3::X, Vec3::Y, 0., 10.);
    let (_, sheet_order) = sheet.to_record().unwrap();
    face_row("single", split_faces(&sheet, &sheet_order, &[0], &[plane(3., 11.)]).unwrap());

    for (key, tool) in [("plane", plane(3., 11.)), ("miss", plane(20., 11.)), ("nick", plane(5., 5.)),
        ("tangent", plane(0., 11.))] {
        solid_row(key, split_body(&body, &tool).unwrap_or_else(|e| panic!("{key}: {e:?}")));
    }
    for (key, u, v) in [("sheet", Vec3::Y, Vec3::Z), ("reversed-sheet", Vec3::Z, Vec3::Y)] {
        let sheet = make_sheet(&mut kernel, Vec3::new(3., 0., 0.), u, v, -1., 11.);
        let (_, sheet_order) = sheet.to_record().unwrap();
        solid_row(key, split_body_by_sheet(&body, &sheet, &sheet_order, 0).unwrap());
    }
    let large = raw_sheet(&mut kernel, Vec3::new(3., 0., 0.), Vec3::Y, Vec3::Z, -1., 11.);
    let small = raw_sheet(&mut kernel, Vec3::new(3., 0., 0.), Vec3::Y, Vec3::Z, 4., 6.);
    let Boolean2dOutcome::Result(holed) = boolean_2d(&mut kernel, large, small, Boolean2d::Difference).unwrap() else {
        panic!("The planar difference did not make a tool with a hole");
    };
    let holed = Body::from_kernel(holed);
    let (_, holed_order) = holed.to_record().unwrap();
    solid_row("holed-sheet", split_body_by_sheet(&body, &holed, &holed_order, 0).unwrap());
    let annulus = Body::from_kernel(super::boolean_face_selection::annulus(&mut kernel, 0., 5.));
    let tool = Tool { surface: SurfaceRecord::Plane { origin: [0., 0., 2.], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] },
        domain: [[-5., 5.], [-5., 5.]] };
    solid_row("annulus", split_body(&annulus, &tool).unwrap());
}

fn plane(x: f64, v_max: f64) -> Tool {
    Tool { surface: SurfaceRecord::Plane { origin: [x, 0., 0.], u_axis: [0., 1., 0.], v_axis: [0., 0., 1.] },
        domain: [[-1., 11.], [-1., v_max]] }
}

fn make_sheet(k: &mut Kernel, origin: Vec3, u: Vec3, v: Vec3, low: f64, high: f64) -> Body {
    Body::from_kernel(raw_sheet(k, origin, u, v, low, high))
}

fn raw_sheet(k: &mut Kernel, origin: Vec3, u: Vec3, v: Vec3, low: f64, high: f64) -> Brep {
    let domain = Extent2d::from_bounds(low, low, high, high);
    let support = Surface::from(Plane::new(origin, u, v, Vec2::new(1., 1.), &domain));
    sheet_on(k, support, 1e-5).unwrap().0
}

fn face_row(key: &str, result: Option<(Body, Vec<usize>)>) {
    let mut row = vec![f64::from(result.is_some())];
    if let Some((body, mut made)) = result {
        row.extend(body.counts().unwrap().map(|count| count as f64));
        made.sort_unstable();
        row.extend(made.into_iter().map(|count| count as f64));
    }
    super::row(&format!("split-faces-{key}"), row);
}

fn solid_row(key: &str, result: Option<(Body, Body)>) {
    let mut row = vec![f64::from(result.is_some())];
    if let Some((back, front)) = result {
        for body in [back, front] {
            row.extend(body.counts().unwrap().map(|count| count as f64));
            row.push(body.volume(1e-8).unwrap());
        }
    }
    super::row(&format!("split-body-{key}"), row);
}
