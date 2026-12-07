use solidcore::{
    Brep, Kernel, Result,
    curve::{curve::Curve, ellipse::Ellipse, line::Line},
    geom::{a_object::BREP_TYPE, axis2_placement::Axis2Placement, extent1d::Extent1d,
        global_solver::{SolutionRequested, SolverOperation}, tol::USE_DEFAULT},
    intersect::topology_solver::{p1::{LocalSolver, LocalSolverKind, TopologySolver}, p2::TopologySolveOptions},
    math::Vec3,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::{CPoint, NOW}},
    query::brep::BrepIdentity,
    topology::{
        EdgeId,
        brep::{p2::ArenaNotifyState, p3::new_brep, p5::create_wire_edge_from_curve, p9::make_shell_vertex},
        brep_cache::{BrepCache, BrepObjects, CacheObject, CacheSource},
    },
};

const TOL: f64 = 1e-8;
const VIEW: [Vec3; 1] = [Vec3::Z];

fn main() -> Result<()> {
    let mut k = Kernel::default();
    let mut line_body = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
    let line = Curve::from(Line::infinite(Vec3::new(0., 2., 1.), Vec3::X, 3, false));
    let line_edge = create_wire_edge_from_curve(&mut k, &mut line_body, line, Extent1d::from_min_max(2., 5.))?;
    edge_case("line-trim", &k, &line_body, line_edge, Vec3::new(0., 0., 10.))?;
    body_case("line-vertex", &k, &line_body, Vec3::new(0., 0., 10.))?;

    let mut body = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
    let polynomial = spline([
        CPoint::new(0.5, 1., 0., NOW), CPoint::new(4., 1., 0.5, NOW), CPoint::new(1., 1., 1., NOW),
    ], false)?;
    let range = Extent1d::from_min_max(0., 1.);
    let edge = create_wire_edge_from_curve(&mut k, &mut body, polynomial, range)?;
    edge_case("spline", &k, &body, edge, Vec3::ZERO)?;
    body_case("wire-wins", &k, &body, Vec3::ZERO)?;

    let mut state = ArenaNotifyState::new(&body);
    make_shell_vertex(&mut body, None, Vec3::new(-6., 0.5, -4.), &mut state.env(None))?;
    body_case("isolated-wins", &k, &body, Vec3::ZERO)?;

    let mut rational_body = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
    let rational = spline([
        CPoint::new(0., 1., 0., 1.), CPoint::new(8., 2., 1., 2.), CPoint::new(4., 4., 4., 4.),
    ], true)?;
    let edge = create_wire_edge_from_curve(&mut k, &mut rational_body, rational, Extent1d::from_min_max(0.15, 0.8))?;
    edge_case("rational-trim", &k, &rational_body, edge, Vec3::ZERO)?;

    let mut circle_body = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
    let placement = Axis2Placement::new(Vec3::new(0., 0., 2.), Vec3::X, Vec3::Y);
    let circle = Curve::from(Ellipse::create_canonical_circle(&k, &placement, 2.,
        Some(&Extent1d::from_min_max(0., 260.)), None)?);
    let range = circle.natural_interval();
    let edge = create_wire_edge_from_curve(&mut k, &mut circle_body, circle, range)?;
    edge_case("circle", &k, &circle_body, edge, Vec3::new(0.25, 1., 12.))?;
    Ok(())
}

fn spline(controls: [CPoint; 3], rational: bool) -> Result<Curve> {
    let net = crv_basic::Curve::new(controls.to_vec(), 2, vec![0., 0., 0., 1., 1., 1.])?;
    Ok(Curve::from(BSplineCurve::from_nurb(net, 3, rational)))
}

fn objects<'a>(brep: &'a Brep, cache: Option<&'a BrepCache>, identity: BrepIdentity<'a>) -> BrepObjects<'a> {
    BrepObjects { preparation: None, brep, brep_id: identity.brep_id, cache,
        keys: identity.keys, owner_of: identity.owner_of }
}

fn edge_case(name: &str, k: &Kernel, brep: &Brep, edge: EdgeId, query: Vec3) -> Result<()> {
    let identity = BrepIdentity::of_brep(brep);
    let objects = objects(brep, None, identity.identity());
    let mut solver = TopologySolver::new(k, &objects, SolverOperation::ProjectedMaximize,
        SolutionRequested::Single, TOL, 0., &VIEW);
    let mut local = LocalSolver::new(LocalSolverKind::PointEdge, false, None);
    local.set_point(query);
    local.solve_it(k, &mut solver, None, Some(CacheObject::Curve(edge)))?;
    let [answer] = solver.base.solutions.as_slice() else { panic!("expected one edge answer for {name}"); };
    let parameter = answer.start.param(0)?;
    let point = brep.edge(edge)?.curve.as_ref().unwrap().evaluate_point(k, parameter)?;
    println!("{name}\t{parameter:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
        point.x, point.y, point.z, answer.start.solution_value);
    Ok(())
}

fn body_case(name: &str, k: &Kernel, brep: &Brep, query: Vec3) -> Result<()> {
    let mut tree = BrepCache::new(BREP_TYPE)?;
    let identity = BrepIdentity::of_brep(brep);
    let named = identity.identity();
    tree.build_trees(k, CacheSource::Brep(brep), |object| object, named.keys)?;
    let objects = objects(brep, Some(&tree), named);
    let solutions = TopologySolver::brep_point_solve(k, &objects, Some(CacheObject::Brep), query, TopologySolveOptions {
        operation: SolverOperation::ProjectedMaximize, requested: SolutionRequested::Single, tolerance_3d: TOL,
        best_answer_so_far_sq: 0., opt_vectors: &VIEW,
    })?;
    let [answer] = solutions.as_slice() else { panic!("expected one body answer for {name}"); };
    let kind = if answer.objects.iter().any(|entry| matches!(entry, Some(CacheObject::Vertex(_)))) { 0 } else { 1 };
    println!("{name}\t{kind}\t{:.17e}", answer.start.solution_value);
    Ok(())
}
