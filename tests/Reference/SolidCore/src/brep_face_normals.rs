use solidcore::geom::{extent2d::Extent2d, tol::USE_DEFAULT, vector2d::Vec2};
use solidcore::kernel::Kernel;
use solidcore::math::Vec3;
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::query::api_queries::{
    edgeuse_face_frame, face_normal_at_edge, face_normal_at_point, face_normal_at_uv, face_parameters_at_point,
};
use solidcore::query::normal::UnitVector;
use solidcore::surface::{plane::Plane, surface::Surface};
use solidcore::topology::brep::{
    p2::ArenaNotifyState, p3::new_brep, p8::{create_face_from_surface, FaceBuildEnv},
};
use solidcore::topology::{brep_cache::{arena_identity, CacheObject}, edgeuse::p1 as eu, face::p2 as fp,
    topology_traverser::Marks};
use solidcore::Result;

fn main() -> Result<()> {
    let mut k = Kernel::default();
    let domain = Extent2d::from_bounds(-1., -2., 3., 1.);
    let surface = Surface::from(Plane::new(Vec3::new(1., 2., 3.), Vec3::X, Vec3::Y, Vec2::new(1., 1.), &domain));
    let mut body = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
    let face = {
        let mut state = ArenaNotifyState::new(&body);
        let mut env = state.env(None);
        let mut marks = Marks::default();
        let mut fenv = FaceBuildEnv { env: &mut env, marks: &mut marks,
            this_face: &|f| arena_identity(CacheObject::Face(f)) };
        create_face_from_surface(&mut k, &mut body, Some(surface), &domain, &mut fenv)?
    };
    let (first, second) = fp::faceuses(&body, face)?;
    let (mut same, mut opposite) = (first.unwrap(), second.unwrap());
    if body.faceuse(same)?.orientation != OrientType::Same {
        std::mem::swap(&mut same, &mut opposite);
    }
    assert_eq!(body.faceuse(opposite)?.orientation, OrientType::Opposite);

    let uv = Vec2::new(0.25, -0.75);
    emit("uv-same", uv, face_normal_at_uv(&k, &body, face, uv, same)?);
    emit("uv-opposite", uv, face_normal_at_uv(&k, &body, face, uv, opposite)?);
    for (name, point, tolerance) in [
        ("on-face", Vec3::new(1.25, 1.25, 3.), 1e-6),
        ("near-face", Vec3::new(1.25, 1.25, 3.00000025), 1e-6),
        ("on-edge", Vec3::new(1.25, 0., 3.), 1e-6),
        ("off-face", Vec3::new(1.25, 1.25, 3.001), 1e-6),
        ("off-trim", Vec3::new(4.5, 1.25, 3.), 1e-6),
        ("zero-tolerance", Vec3::new(1.25, 1.25, 3.), 0.),
    ] {
        match face_parameters_at_point(&k, &mut body, face, point, tolerance) {
            Ok(Some(site)) => emit(name, site, face_normal_at_point(&k, &mut body, face, point, tolerance, same)?.unwrap()),
            Ok(None) => println!("{name}\t0\t0\t0\t0\t0\t0\t0"),
            Err(_) => println!("{name}\t-1\t0\t0\t0\t0\t0\t0"),
        }
    }

    let edge_uses: Vec<_> = body.edgeuses().ids().collect();
    for use_ in edge_uses {
        if eu::face(&body, use_)? != Some(face) {
            continue;
        }
        let edge = body.edgeuse(use_)?.edge.unwrap();
        let record = body.edge(edge)?;
        let range = record.interval;
        let curve = record.curve.as_ref().unwrap();
        let begin = curve.evaluate_point(&k, range.min())?;
        let end = curve.evaluate_point(&k, range.max())?;
        if begin.y != 0. || end.y != 0. {
            continue;
        }
        let (a, b) = if begin.x < end.x { (range.min(), range.max()) } else { (range.max(), range.min()) };
        for (name, t, side) in [
            ("edge-quarter", a + (b - a) * 0.25, same),
            ("edge-reversed", a + (b - a) * 0.25, opposite),
            ("edge-clamped", a - (b - a), same),
        ] {
            let f = edgeuse_face_frame(&k, &mut body, use_, t, side)?;
            emit(name, f.uv, f.normal);
        }
        let f = face_normal_at_edge(&k, &mut body, edge, face, same)?;
        emit("edge-midpoint", f.uv, f.normal);
        return Ok(());
    }
    panic!("the rectangle has no bottom edge");
}

fn emit(name: &str, uv: Vec2, n: UnitVector) {
    println!("{name}\t1\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
        uv.x, uv.y, n.value.x, n.value.y, n.value.z, n.bound);
}
