use solidcore::{
    Brep, Kernel, eval::SurfaceEval,
    mass::integrator::properties::{brep_area, brep_volume_default},
    math::Point3,
    primitive::api_primitives::create_box,
    query::face::p1::point_on_face,
};
use solidcore_convert::{brep::to_record, surface};
use solidcore_record::brep::Surface;
use solidcore_tess::{MeshTolerance, plan};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    for (name, origin, [length, width, height], radius) in [
        ("regular", Point3::ZERO, [6., 8., 10.], 1.25),
        ("shallow", Point3::new(-13., 4., 8.), [11., 7., 3.], 0.875),
    ] {
        let mut kernel = Kernel::default();
        let mut body = create_box(&mut kernel, origin, length, width, height)?;
        let edges = body.edge_list().to_vec();
        super::ball_corners::round(&mut kernel, &mut body, &edges, radius)?;
        write_observations(name, &mut kernel, &mut body, length.hypot(width).hypot(height))?;
    }
    Ok(())
}

pub(super) fn write_observations(name: &str, kernel: &mut Kernel, body: &mut Brep, diagonal: f64) -> Result<(), Box<dyn Error>> {
    let area = brep_area(kernel, body, 1e-7)?;
    let volume = brep_volume_default(kernel, body, 1e-7)?;
    let (record, order) = to_record(kernel, body)?;
    let planes = record.faces.iter().filter(|face| {
        matches!(face.surface, Surface::Plane { .. } | Surface::PlaneThrough { .. })
    }).count();
    let balls = record.faces.iter().filter(|face| matches!(face.surface, Surface::BallPatch { .. })).count();
    let edge_patches = record.faces.len() - planes - balls;
    println!("{name}\t{}\t{}\t{}\t{}\t{planes}\t{edge_patches}\t{balls}\t{area:.17e}\t{volume:.17e}",
        record.vertices.len(), record.edges.len(), record.faces.len(), record.regions.len());
    print!("{name}-samples");
    for (face, &id) in record.faces.iter().zip(&order.faces) {
        let form = surface(face.nurbs.as_ref().unwrap_or(&face.surface))?;
        let eval = SurfaceEval::new(&form)?;
        let mut sample = None;
        // Try the established midpoint probes at the tighter tolerance first.
        // Trimmed rational rounds can have a closer usable point away from the midpoint.
        'search: for tolerance in [1e-8, 1e-6] {
            for (u, v) in [(0.5, 0.5), (0.2, 0.5), (0.8, 0.5), (0.5, 0.2), (0.5, 0.8),
                           (0.1, 0.1), (0.1, 0.9), (0.9, 0.1), (0.9, 0.9)] {
                let uv = [u, v];
                let at = std::array::from_fn(|i| face.domain[i][0] + uv[i] * (face.domain[i][1] - face.domain[i][0]));
                let point = eval.point(at).ok_or("Cannot evaluate a rounded-box face")?;
                if point_on_face(kernel, body, id, Point3::new(point.x, point.y, point.z), tolerance)?.is_some() {
                    sample = Some(point);
                    break 'search;
                }
            }
        }
        let point = sample.ok_or_else(|| format!("No point on a trimmed face of {name}"))?;
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
    }
    println!();
    let (planned, stats) = plan(&record, &MeshTolerance::chord(0.005), diagonal)?;
    let (mesh, refused) = planned.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Unmeshed rounded-box faces: {:?}, {refused:?}", stats.unmeshed).into());
    }
    super::measure_mesh(&format!("{name}-mesh"), &mesh);
    Ok(())
}
