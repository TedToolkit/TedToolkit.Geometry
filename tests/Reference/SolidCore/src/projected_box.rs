use solidcore::{
    Kernel, Result,
    geom::{extent3d::Extent3d, global_solver::{SolutionRequested, SolverOperation}, tol::USE_DEFAULT},
    intersect::topology_solver::p1::TopologySolver,
    math::Vec3,
    query::brep::BrepIdentity,
    topology::{brep::p3::new_brep, brep_cache::BrepObjects},
};

fn main() -> Result<()> {
    let mut kernel = Kernel::default();
    let body = new_brep(&mut kernel, USE_DEFAULT, USE_DEFAULT)?;
    let identity = BrepIdentity::of_brep(&body);
    let id = identity.identity();
    let objects = BrepObjects { preparation: None, brep: &body, brep_id: id.brep_id, cache: None,
        keys: id.keys, owner_of: id.owner_of };
    let origin = Extent3d::from_points(Vec3::ZERO, Vec3::ZERO);
    let twice_normal = Vec3::new(0., 0., 2.);
    for (name, operation, distance) in [
        ("min-close", SolverOperation::ProjectedMinimize, 1. + 5e-6),
        ("min-far", SolverOperation::ProjectedMinimize, 1. + 2e-5),
        ("max-close", SolverOperation::ProjectedMaximize, 1. - 5e-6),
        ("max-far", SolverOperation::ProjectedMaximize, 1. - 2e-5),
    ] {
        let normal = [twice_normal];
        let solver = TopologySolver::new(&kernel, &objects, operation, SolutionRequested::All, 1e-5, 1., &normal);
        let end = Vec3::new(distance / 4., 0., 3.);
        let target = Extent3d::from_points(end, end);
        println!("{name}\t{}\t{distance:.17e}", u8::from(solver.may_contain_answer(&origin, &target)?));
    }
    let axes = [Vec3::Z, Vec3::Y];
    for (name, low, high) in [
        ("forward", Vec3::new(0., 10., 5.), Vec3::new(0., 10., 5.)),
        ("backward", Vec3::new(0., -10., 0.), Vec3::new(0., -10., 0.)),
        ("one-degree", Vec3::new(10. * 1_f64.to_radians().tan(), 10., 0.),
            Vec3::new(10. * 1_f64.to_radians().tan(), 10., 0.)),
        ("oblique", Vec3::new(10., 10., 0.), Vec3::new(10., 10., 0.)),
        ("wide", Vec3::new(-2., 2., 100.), Vec3::new(6., 3., 101.)),
        ("excluded", Vec3::new(10., 1., 100.), Vec3::new(20., 2., 101.)),
        ("coincident", Vec3::ZERO, Vec3::ZERO),
    ] {
        let target = Extent3d::from_points(low, high);
        let solver = TopologySolver::new(&kernel, &objects, SolverOperation::DirectedMaximize,
            SolutionRequested::All, 1e-5, 0., &axes);
        println!("{name}\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            u8::from(solver.may_contain_answer(&origin, &target)?), low.x, low.y, low.z, high.x, high.y, high.z);
    }
    Ok(())
}
