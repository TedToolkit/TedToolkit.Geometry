use std::error::Error;

use solidcore::{
    Kernel, Point3,
    blend::fillet_executive::session::FilletSession,
    boolean::api_brep::boolean_intersection,
    kernel::UpstreamFixes,
    primitive::api_primitives::{create_box, create_cone},
};
use solidcore_convert::brep::to_record;
use solidcore_ops::Body;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    for (name, bottom, top) in [("narrowing", 21., 17.), ("widening", 17., 21.)] {
        let mut k = Kernel::default();
        k.fixes = UpstreamFixes::all();
        let bar = create_box(&mut k, Point3::new(0., -5., 0.), 30., 10., 10.)?;
        let cone = create_cone(&mut k, Point3::new(0., 0., -1.), bottom, top, 12.)?;
        let mut solid = boolean_intersection(&mut k, bar, cone)?;
        let edge = super::ball_corners::pick(&k, &solid, Point3::new(10., -5., 10.))?;
        let (before, _) = to_record(&mut k, &mut solid).map_err(|e| format!("{e:?}"))?;
        println!("{name}-source\t{}", serde_json::to_string(&before)?);
        {
            let mut session = FilletSession::new(&mut k, &mut solid)?;
            session.prepare_constant_radius_edges(&mut k, &[edge], 2., 1, 1, 1.)?;
            session.do_fillet(&mut k)?;
        }
        let volume = Body::from_kernel(solid.clone_standing_for_self()?).volume(1e-8)?;
        println!("{name}\t{volume:.17e}\t{}\t{}\t{}", solid.faces().ids().count(),
            solid.edges().ids().count(), solid.vertices().ids().count());
        let (after, _) = to_record(&mut k, &mut solid).map_err(|e| format!("{e:?}"))?;
        println!("{name}-solid\t{}", serde_json::to_string(&after)?);
    }
    Ok(())
}
