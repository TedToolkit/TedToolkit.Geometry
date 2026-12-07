use solidcore::{
    Result,
    geom::tools::{find_first_point_within_tol_to_pnt, find_first_vertex_within_tol_to_pnt},
    math::Vec3,
    topology::{Brep, vertex::set_tolerance},
};

fn p(x: f64) -> Vec3 {
    Vec3::new(x, 0., 0.)
}

fn main() -> Result<()> {
    for (name, coordinates, target, tolerance) in [
        ("point-single-hit", &[0., 5., 0.001][..], 0, 0.01),
        ("point-double-hit", &[0., 0.001, -0.001], 0, 0.01),
        ("point-alone", &[1.], 0, 1.),
        ("point-limit", &[0.25, 0.125, 0.], 1, 0.125),
    ] {
        let points: Vec<_> = coordinates.iter().copied().map(p).collect();
        let hit = find_first_point_within_tol_to_pnt(&points, target, tolerance)?;
        println!("{name}\t{}\t{}\t{:.17e}\t{:.17e}", u8::from(hit.found), hit.index,
            hit.closest_distance, hit.second_closest_distance);
    }

    let mut brep = Brep::new();
    let a = brep.add_vertex(p(0.1))?;
    let b = brep.add_vertex(p(0.2))?;
    let c = brep.add_vertex(p(0.3))?;
    let almost = brep.add_vertex(p(5e-13))?;
    let exact = brep.add_vertex(p(0.))?;
    set_tolerance(&mut brep, b, 0.2, false, false)?;
    set_tolerance(&mut brep, c, 0.3, false, false)?;
    for (name, candidates, tolerance) in [
        ("vertex-empty", &[][..], 1.),
        ("vertex-rejected", &[a], 0.05),
        ("vertex-tolerance", &[c, b, a], 0.05),
        ("vertex-coincident-first", &[a, almost, exact], 0.),
        ("vertex-exact-first", &[exact, almost], 0.),
    ] {
        let hit = find_first_vertex_within_tol_to_pnt(&brep, candidates, Vec3::ZERO, tolerance)?;
        println!("{name}\t{}\t{}\t{:.17e}", u8::from(hit.found), hit.index, hit.distance);
    }
    Ok(())
}
