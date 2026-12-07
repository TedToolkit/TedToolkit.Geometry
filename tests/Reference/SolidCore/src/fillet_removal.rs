// Replays WR-606 from fork_5b0534b_exact_fillet_removal.rs at the pinned revision.
use std::error::Error;
use solidcore::{
    Kernel,
    blend::{fillet_executive::api::fillet_edges, fillet_removal::FilletRemoval},
    math::Point3,
    primitive::api_primitives::create_box,
    surface::plane::Plane,
    topology::face::p2 as face,
};

pub fn run() -> Result<(), Box<dyn Error>> {
    for (name, exact) in [("removal-default", false), ("removal-exact", true)] {
        let mut kernel = Kernel::default();
        let mut body = create_box(&mut kernel, Point3::ZERO, 20., 20., 20.)?;
        let rail = super::ball_corners::pick(&kernel, &body, Point3::new(10., 0., 20.))?;
        fillet_edges(&mut kernel, &mut body, &[rail], 2., 1, 1, 1.)?;
        let round = body.face_list().iter().copied().find(|&id|
            face::surface(&body, id).unwrap().is_some_and(|s| !s.is_kind_of(Plane::TYPE).unwrap())
        ).ok_or("Missing curved face")?;
        super::variable_edge_junctions::write_measured_round(&format!("{name}-source"), &mut kernel, &mut body, 1200.0_f64.sqrt())?;
        body.set_editing_enabled(true);
        let mut edit = FilletRemoval::new(round, face::tolerance(&body, round)?);
        edit.set_exact_only(exact);
        edit.remove_face(&mut kernel, &mut body)?;
        body.refresh_cached_topology();
        println!("{name}-not-exact\t{}", u32::from(edit.not_exact()));
        super::variable_edge_junctions::write_measured_round(name, &mut kernel, &mut body, 1200.0_f64.sqrt())?;
    }
    Ok(())
}
