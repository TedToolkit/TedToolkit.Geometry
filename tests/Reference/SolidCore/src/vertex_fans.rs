use solidcore::{
    Brep, Kernel, Point3, VertexId,
    blend::fillet_executive::session::FilletSession,
    boolean::api_brep::boolean_difference,
    geom::attribute::{AttributeStore, ObjectKey},
    mass::integrator::properties::{PropertyAttributes, brep_area, brep_volume},
    primitive::api_primitives::create_box,
    topology::{edge, vertex, brep::vertex_fans::{split_vertex_by_fans, join_vertex_fans}},
};
use solidcore_ops::Body;

use super::row;

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut k = Kernel::default();
    let box_at = |k: &mut Kernel, at: f64, size: f64| create_box(k, Point3::new(at, at, at), size, size, size);
    let source = Body::from_kernel(up_down_squares(&mut k)?);
    let (record, _) = source.to_record()?;
    println!("opposite-octants-record\t{}", serde_json::to_string(&record)?);
    let (mut body, _) = solidcore_convert::brep::to_kernel(&mut k, &record, true)?;
    let original = at(&body, Point3::ZERO);
    let before = body.vertices().ids().count();
    let before_degree = vertex::edges(&body, original, None)?.len();
    let before_volume = volume(&k, &mut body)?;
    let made = split_vertex_by_fans(&mut body, original)?;
    let child = made[0];
    let split_count = body.vertices().ids().count();
    let first = endpoints(&body, original)?;
    let second = endpoints(&body, child)?;
    let split_volume = volume(&k, &mut body)?;
    let tolerance_matches = vertex::tolerance(&body, original)? == vertex::tolerance(&body, child)?;
    let repeat = split_vertex_by_fans(&mut body, original)?.is_empty() &&
        split_vertex_by_fans(&mut body, child)?.is_empty();
    join_vertex_fans(&mut body, original, child)?;
    let after = body.vertices().ids().count();
    let after_degree = vertex::edges(&body, original, None)?.len();
    let after_volume = volume(&k, &mut body)?;
    row("opposite-octants", vec![
        before as f64, before_degree as f64, before_volume, made.len() as f64, split_count as f64, split_volume,
        f64::from(tolerance_matches), f64::from(repeat), after as f64, after_degree as f64, after_volume,
    ]);
    // Compare each fan's incident geometry before comparing which snapshot ID keeps it.
    let mut fans = [first, second];
    fans.sort_by(|a, b| a[0][0].total_cmp(&b[0][0]));
    for (i, fan) in fans.into_iter().enumerate() {
        row(&format!("fan-{i}"), fan.into_iter().flatten().collect());
    }

    let mut cube = box_at(&mut k, 0., 1.)?;
    let a = at(&cube, Point3::ZERO);
    let b = at(&cube, Point3::new(1., 0., 0.));
    let c = at(&cube, Point3::new(1., 1., 1.));
    let split = split_vertex_by_fans(&mut cube, a)?.len();
    let degree = vertex::edges(&cube, a, None)?.len();
    row("cube", vec![split as f64, degree as f64,
        f64::from(join_vertex_fans(&mut cube, a, b).is_err()),
        f64::from(join_vertex_fans(&mut cube, a, a).is_err()),
        f64::from(join_vertex_fans(&mut cube, a, c).is_err()),
    ]);
    Ok(())
}

pub(super) fn run_blends(section: u32) -> Result<(), Box<dyn std::error::Error>> {
    for (name, sign, leg, passes) in [
        ("lower", -1, 1., 1), ("upper", 1, 1., 1), ("both", 0, 1., 1),
        ("refused", 0, 30., 1), ("refused-repeat", 0, 30., 2),
    ] {
        let mut k = Kernel::default();
        let mut body = up_down_squares(&mut k)?;
        let mut ids = Vec::new();
        for id in body.edges().ids() {
            let (Some(a), Some(b)) = edge::start_end_vertices(&body, id)? else { continue };
            let [a, b] = [vertex::point(&body, a)?, vertex::point(&body, b)?];
            if a.x == 0. && a.y == 0. && b.x == 0. && b.y == 0. && a.z != b.z &&
               (sign == 0 || (a.z + b.z) * f64::from(sign) > 0.) {
                ids.push(id);
            }
        }
        assert_eq!(ids.len(), if sign == 0 { 2 } else { 1 });
        let mut session = FilletSession::new(&mut k, &mut body)?;
        for _ in 0..passes {
            session.prepare_constant_radius_edges(&mut k, &ids, leg, section, 1, 1.)?;
        }
        let accepted = session.do_fillet(&mut k).is_ok();
        drop(session);
        let at_origin: Vec<_> = body.vertices().ids()
            .filter(|&v| vertex::point(&body, v).unwrap().distance(Point3::ZERO) < 1e-9).collect();
        let origin_edges = at_origin.iter().map(|&v| vertex::edges(&body, v, None).unwrap().len()).sum::<usize>();
        let mut observed = vec![f64::from(accepted), leg, at_origin.len() as f64, origin_edges as f64,
            body.vertices().ids().count() as f64, body.edges().ids().count() as f64, body.faces().ids().count() as f64];
        if accepted {
            observed.extend([volume(&k, &mut body)?, brep_area(&k, &mut body, 1e-8)?]);
        }
        row(name, observed);
    }
    Ok(())
}

fn up_down_squares(k: &mut Kernel) -> solidcore::Result<Brep> {
    let base = create_box(k, Point3::new(-10., -10., -10.), 20., 20., 20.)?;
    let up = create_box(k, Point3::ZERO, 10., 10., 10.)?;
    let down = create_box(k, Point3::new(-10., -10., -10.), 10., 10., 10.)?;
    let once = boolean_difference(k, base, up)?;
    boolean_difference(k, once, down)
}

fn at(body: &Brep, point: Point3) -> VertexId {
    body.vertices().ids().find(|&id| vertex::point(body, id).unwrap().distance(point) < 1e-9).unwrap()
}

fn endpoints(body: &Brep, id: VertexId) -> solidcore::Result<Vec<[f64; 3]>> {
    let mut ends = Vec::new();
    for e in vertex::edges(body, id, None)? {
        let (a, b) = edge::start_end_vertices(body, e)?;
        let point = vertex::point(body, if a == Some(id) { b.unwrap() } else { a.unwrap() })?;
        ends.push([point.x, point.y, point.z]);
    }
    ends.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])).then(a[2].total_cmp(&b[2])));
    Ok(ends)
}

fn volume(k: &Kernel, body: &mut Brep) -> solidcore::Result<f64> {
    body.refresh_cached_topology();
    let store = AttributeStore::default();
    let attrs = PropertyAttributes { store: &store, key_of: &|_| ObjectKey(0) };
    brep_volume(k, body, 1e-8, &attrs)
}

