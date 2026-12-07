// Adapts the prism setup in SolidCore's fork_b9d6a72_equal_area_wedges.rs for a circular section.
use solidcore::{
    Kernel, Vec3, Point3,
    blend::fillet_executive::api::fillet_edges,
    curve::curve::Curve,
    primitive::api_curves::create_line_segment,
    sweep::api_brep::create_linear_sweep,
    mass::integrator::properties::{brep_area, brep_volume_default, face_area},
    topology::{edge, vertex, EdgeId, brep::{p2::is_manifold_solid, validation::{CheckLevel, check_brep}}},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| measure().map_err(|err| err.to_string()))?
        .join().map_err(|_| "open-edge round probe panicked")??;
    Ok(())
}

fn measure() -> Result<(), Box<dyn Error>> {
    let radius = 0.5;
    for (key, angle, direction) in [
        ("acute-prism", std::f64::consts::PI / 3., Vec3::Z),
        ("obtuse-prism", std::f64::consts::PI * 2. / 3., Vec3::Z),
        ("tilted-prism", std::f64::consts::PI / 3., Vec3::new(0.25, 0.2, 1.).unitize()?),
        ("concave-prism", std::f64::consts::PI / 2., Vec3::Z),
    ] {
        let mut k = Kernel::default();
        let (points, origin) = if key == "concave-prism" {
            (vec![Point3::ZERO, Point3::new(8., 0., 0.), Point3::new(8., 2., 0.), Point3::new(2., 2., 0.),
                Point3::new(2., 8., 0.), Point3::new(0., 8., 0.)], Point3::new(2., 2., 0.))
        } else {
            (vec![Point3::ZERO, Point3::new(8., 0., 0.), Point3::new(8. * angle.cos(), 8. * angle.sin(), 0.)], Point3::ZERO)
        };
        let mut sides = Vec::new();
        for i in 0..points.len() {
            sides.push(Curve::from(create_line_segment(points[i], points[(i + 1) % points.len()])?));
        }
        let mut body = create_linear_sweep(&mut k, &sides.iter().map(Some).collect::<Vec<_>>(), direction, 4., true)?;
        let expected = origin + direction * 4.;
        let mut selected: Option<EdgeId> = None;
        for id in body.edges().ids() {
            let (Some(a), Some(b)) = (edge::start_vertex(&body, id)?, edge::end_vertex(&body, id)?) else { continue };
            let a = vertex::point(&body, a)?;
            let b = vertex::point(&body, b)?;
            let matches = |p: Point3, q: Point3| p.distance(origin) < 1e-8 && q.distance(expected) < 1e-8;
            if (matches(a, b) || matches(b, a)) && selected.replace(id).is_some() {
                return Err(format!("{key}: ambiguous edge").into());
            }
        }
        let edge = selected.ok_or("missing edge")?;
        let count = body.face_list().len();
        let area = brep_area(&k, &mut body, 1e-8)?;
        let volume = brep_volume_default(&k, &mut body, 1e-8)?;
        fillet_edges(&mut k, &mut body, &[edge], radius, 1, 1, 1.).map_err(|e| format!("{key}: {e}"))?;
        if !is_manifold_solid(&body)? || !check_brep(&mut k, &mut body, CheckLevel::Level2)?.lines().is_empty() {
            return Err(format!("{key}: invalid B-rep").into());
        }
        // All original prism faces retain more than half a cylinder's area.
        let mut round = None;
        for id in body.face_list().to_vec() {
            let area = face_area(&k, &mut body, id, 1e-8)?;
            if area < 4. * std::f64::consts::PI * radius && round.replace(area).is_some() {
                return Err(format!("{key}: ambiguous round face").into());
            }
        }
        let inserted = round.ok_or("missing round face")?;
        let count_change = body.face_list().len() as isize - count as isize;
        let area_change = brep_area(&k, &mut body, 1e-8)? - area;
        let volume_change = brep_volume_default(&k, &mut body, 1e-8)? - volume;
        println!("{key}\t{count_change}\t{area_change:.17e}\t{volume_change:.17e}\t{inserted:.17e}");
    }
    Ok(())
}
