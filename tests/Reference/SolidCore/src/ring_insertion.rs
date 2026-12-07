// Replays the complete fixed-revision fillet executive on closed solid edges.
use solidcore::{
    Brep, Kernel,
    blend::{fillet_executive::api::fillet_edges, fillet_removal::ring::RingFilletRemoval},
    boolean::api_brep::{boolean_intersection, boolean_union},
    curve::curve::Curve,
    eval::Frame,
    mass::integrator::properties::{brep_area, brep_volume_default, face_area},
    math::{Point2, Point3, Vec3},
    primitive::{api_curves::create_ellipse, api_primitives::{create_box, create_cone, create_cylinder, create_sphere, create_torus}},
    prism::{extrude::extrude_region, profile::{Loop2, Region2, Seg2}},
    sweep::api_brep::create_linear_sweep,
    topology::{
        EdgeId, edge, vertex,
        brep::{p2::is_manifold_solid, validation::{CheckLevel, check_brep}},
    },
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| measure().map_err(|error| error.to_string()))?
        .join().map_err(|_| "ring insertion worker panicked")??;
    Ok(())
}

fn measure() -> Result<(), Box<dyn Error>> {
    for (name, radius, height) in [
        ("cylinder", 3., 4.),
        ("frustum", 3., 4.),
        ("hollow-inner", 3., 4.),
        ("concave-boss", 3., 4.),
        ("sphere-shoulder", 4., 6.),
        ("torus-outer", 8., 0.),
        ("elliptic-rim", 3., 4.),
    ] {
        let mut k = Kernel::default();
        let mut body = make_solid(&mut k, name).map_err(|e| format!("{name} source: {e}"))?;
        let old_faces = body.face_list().len();
        let old_area = brep_area(&k, &mut body, 1e-8)?;
        let old_volume = brep_volume_default(&k, &mut body, 1e-8)?;
        let rim = find_rim(&body, radius, height)?;
        fillet_edges(&mut k, &mut body, &[rim], 0.5, 1, 1, 1.).map_err(|e| format!("{name} fillet: {e}"))?;
        if !is_manifold_solid(&body)? || !check_brep(&mut k, &mut body, CheckLevel::Level2)?.lines().is_empty() {
            return Err(format!("{name}: invalid solid after inserting its ring").into());
        }
        let mut round = None;
        for face in body.face_list().to_vec() {
            if RingFilletRemoval::is_ring(&k, &mut body, Some(face), 2.)? && round.replace(face).is_some() {
                return Err(format!("{name}: ambiguous round face").into());
            }
        }
        let fillet_area = face_area(&k, &mut body, round.ok_or("missing inserted face")?, 1e-8)?;
        let area_change = brep_area(&k, &mut body, 1e-8)? - old_area;
        let volume_change = brep_volume_default(&k, &mut body, 1e-8)? - old_volume;
        let face_change = body.face_list().len() as isize - old_faces as isize;
        println!("{name}\t{face_change}\t{area_change:.17e}\t{volume_change:.17e}\t{fillet_area:.17e}");
    }
    Ok(())
}

pub(super) fn make_solid(k: &mut Kernel, name: &str) -> Result<Brep, Box<dyn Error>> {
    Ok(match name {
        "cylinder" => create_cylinder(k, Point3::ZERO, 3., 4.)?,
        "frustum" => create_cone(k, Point3::ZERO, 5., 3., 4.)?,
        "hollow-inner" => {
            let frame = Frame { origin: [0., 0., 0.], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
            let circle = |radius, sweep| Loop2 { segs: vec![Seg2::Arc {
                center: Point2::new(0., 0.), radius, start: 0., sweep,
            }] };
            let annulus = Region2 { outer: circle(6., std::f64::consts::TAU), holes: vec![circle(3., -std::f64::consts::TAU)] };
            extrude_region(k, &frame, &annulus, 0., 4.)?
        }
        "concave-boss" => {
            let plate = create_box(k, Point3::new(-6., -6., 0.), 12., 12., 4.)?;
            let boss = create_cylinder(k, Vec3::new(0., 0., 4.), 3., 4.)?;
            boolean_union(k, plate, boss)?
        }
        "sphere-shoulder" => {
            let stem = create_cylinder(k, Vec3::ZERO, 4., 6.)?;
            let ball = create_sphere(k, Point3::new(0., 0., 3.), 5.)?;
            let clip = create_box(k, Point3::new(-6., -6., 6.), 12., 12., 3.)?;
            let cap = boolean_intersection(k, ball, clip)?;
            boolean_union(k, stem, cap)?
        }
        "torus-outer" => {
            let ring = create_torus(k, Point3::ZERO, 6., 2.)?;
            let clip = create_box(k, Point3::new(-9., -9., 0.), 18., 18., 3.)?;
            boolean_intersection(k, ring, clip)?
        }
        "elliptic-rim" => {
            let ellipse = Curve::from(create_ellipse(k, Point3::ZERO, 3., 2.)?);
            create_linear_sweep(k, &[Some(&ellipse)], Vec3::Z, 4., true)?
        }
        _ => return Err("unknown ring insertion source".into()),
    })
}

pub(super) fn find_rim(body: &Brep, radius: f64, height: f64) -> Result<EdgeId, Box<dyn Error>> {
    let mut found = None;
    for e in body.edges().ids() {
        if edge::is_closed(body, e)? && let Some(start) = edge::start_vertex(body, e)? {
            let p = vertex::point(body, start)?;
            if (p.z - height).abs() <= 1e-8 && (p.x.hypot(p.y) - radius).abs() <= 1e-8 && found.replace(e).is_some() {
                return Err("ambiguous closed rim".into());
            }
        }
    }
    found.ok_or("missing closed rim".into())
}
