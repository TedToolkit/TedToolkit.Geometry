#[path = "trimmed_face_silhouettes.rs"]
#[allow(dead_code)]
mod fixture;

use solidcore::{
    Brep, Kernel, Result,
    geom::{tools::find_face, vector2d::Vec2},
    math::Vec3,
    primitive::api_primitives::create_box,
    query::brep::BrepIdentity,
    topology::brep::{p2::ArenaNotifyState, p9::make_shell_vertex},
};

fn main() -> Result<()> {
    let mut kernel = Kernel::default();
    let mut empty = Brep::new();
    emit("empty", &kernel, &mut empty, Vec3::ZERO, 0.001)?;
    let mut box3 = create_box(&mut kernel, Vec3::ZERO, 1., 1., 1.)?;
    for (name, point) in [
        ("box-top", Vec3::new(0.25, 0.70, 1.)),
        ("box-top-offset", Vec3::new(0.25, 0.70, 3.)),
        ("box-side", Vec3::new(-0.2, 0.4, 0.55)),
        ("box-edge", Vec3::new(1.2, 0.4, 1.3)),
        ("box-corner", Vec3::new(1.2, 1.3, 1.4)),
    ] {
        emit(name, &kernel, &mut box3, point, 0.001)?;
    }
    let isolated = Vec3::new(0.4, 0.6, 1.03);
    let mut state = ArenaNotifyState::new(&box3);
    make_shell_vertex(&mut box3, None, isolated, &mut state.env(None))?;
    emit("vertex-narrow", &kernel, &mut box3, isolated, 0.001)?;
    emit("vertex-wide", &kernel, &mut box3, isolated, 0.04)?;

    let (mut holed, _, surface, _) = fixture::holed_bowl(&mut kernel)?;
    emit("holed-interior", &kernel, &mut holed, surface.evaluate_point(&kernel, Vec2::new(0.25, 0.3))?, 0.001)?;
    emit("holed-cutout", &kernel, &mut holed, surface.evaluate_point(&kernel, Vec2::new(0.5, 0.5))?, 0.001)?;
    emit("holed-wide-band", &kernel, &mut holed, surface.evaluate_point(&kernel, Vec2::new(0.5, 0.5))?, 0.2)?;
    Ok(())
}

fn emit(name: &str, k: &Kernel, brep: &mut Brep, query: Vec3, band: f64) -> Result<()> {
    brep.set_tolerance(band / 100.);
    let provenance = BrepIdentity::of_brep(brep);
    let identity = provenance.identity();
    if let Some(id) = find_face(k, brep, identity.brep_id, query, identity.keys, identity.owner_of)? {
        let face = brep.face(id)?;
        let center = face.surface.as_ref().unwrap().evaluate_point(k, face.uv_domain.evaluate(0.5, 0.5))?;
        println!("{name}\t1\t{:.17e}\t{:.17e}\t{:.17e}", center.x, center.y, center.z);
    } else {
        println!("{name}\t0");
    }
    Ok(())
}
