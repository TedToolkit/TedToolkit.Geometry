use solidcore::{
    Kernel, Point3,
    blend::fillet_executive::api::create_face_from_surface,
    nurbs::{
        b_spline_curve::BSplineCurve,
        b_spline_surface::BSplineSurface,
        b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType},
    },
    surface::surface::Surface,
    topology::brep::p4::stitch_faces,
};
use solidcore_convert::brep::{to_kernel_body, to_record};
use solidcore_ops::{
    Body, make_box,
    sweep::Curve,
    trim::{remove_faces, split_face_by_curves},
};
use solidcore_record::brep::Surface as RecordSurface;

const SQUARE: [[f64; 2]; 4] = [[0.25, 0.25], [0.75, 0.25], [0.75, 0.75], [0.25, 0.75]];
const PENTAGON: [[f64; 2]; 5] = [[0.12, 0.1], [0.77, 0.19], [0.9, 0.48], [0.68, 0.79], [0.24, 0.75]];
const TOLERANCE: f64 = 1e-6;

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let original = make_box([0.; 3], [1.; 3])?;
    let opened = open_cap(open_cap(original, 0., &SQUARE)?, 1., &PENTAGON)?;
    let mut kernel = Kernel::default();
    let (record, _) = opened.to_record()?;
    let mut body = to_kernel_body(&mut kernel, &record, true)
        .map_err(|error| format!("retained shell: {error:?}"))?;
    let square = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::new(0.25, 0.25, 0.), Point3::new(0.75, 0.25, 0.),
        Point3::new(0.25, 0.75, 0.), Point3::new(0.75, 0.75, 0.),
    )?);
    create_face_from_surface(&mut kernel, &mut body, &square)?;
    let plane = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::new(0., 0., 1.), Point3::new(1., 0., 1.),
        Point3::new(0., 1., 1.), Point3::new(1., 1., 1.),
    )?);
    let spatial = lines(3, 1., &PENTAGON)?;
    let parameters = lines(2, 0., &PENTAGON)?.into_iter().map(Some).collect::<Vec<_>>();
    let patches = BSplineSurface::create_corner_blend(&kernel, &spatial, &[OrientType::Same; 5],
        &parameters, &[Some(BlendNeighbour { surface: &plane }); 5], TOLERANCE, 0.007, false)?;
    for patch in patches {
        create_face_from_surface(&mut kernel, &mut body, &Surface::from(patch))?;
    }
    let stitch = stitch_faces(&mut kernel, &mut body, TOLERANCE, None, false)?;
    body.refresh_cached_topology();
    let (record, _) = to_record(&mut kernel, &mut body)
        .map_err(|error| format!("closed shell: {error:?}"))?;
    let (closed, _) = Body::from_record(&record, true)?;
    let values = [
        record.faces.len() as f64, record.edges.len() as f64, record.vertices.len() as f64,
        stitch.lamina_edges as f64, closed.area(1e-8)?, closed.volume(1e-8)?,
    ];
    print!("square-and-pentagon");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
    Ok(())
}

fn lines(dimension: u64, z: f64, points: &[[f64; 2]]) -> solidcore::Result<Vec<BSplineCurve>> {
    points.iter().zip(points.iter().cycle().skip(1)).map(|(&[ax, ay], &[bx, by])|
        BSplineCurve::create_line_segment(dimension, Point3::new(ax, ay, z), Point3::new(bx, by, z))).collect()
}

fn open_cap(body: Body, z: f64, points: &[[f64; 2]]) -> Result<Body, Box<dyn std::error::Error>> {
    let (record, order) = body.to_record()?;
    let cap = record.faces.iter().position(|face| matches!(&face.surface,
        RecordSurface::Plane { origin, u_axis, v_axis, .. }
        if (origin[2] - z).abs() < 1e-9 && u_axis[2].abs() < 1e-9 && v_axis[2].abs() < 1e-9
    )).ok_or("missing box cap")?;
    let cutters = points.iter().zip(points.iter().cycle().skip(1)).map(|(&[ax, ay], &[bx, by])|
        Curve::Line { start: [ax, ay, z], end: [bx, by, z] }).collect::<Vec<_>>();
    let (divided, regions) = split_face_by_curves(&body, &order, cap, &cutters, TOLERANCE)?;
    let (_, divided_order) = divided.to_record()?;
    let mut opening = None;
    let mut smallest_area = f64::INFINITY;
    for region in &regions {
        let area = divided.face_area(&divided_order, region.face, 1e-8)?;
        if area < smallest_area {
            opening = Some(region.face);
            smallest_area = area;
        }
    }
    let opening = opening.ok_or("missing opening region")?;
    Ok(remove_faces(&divided, &divided_order, &[opening])?)
}
