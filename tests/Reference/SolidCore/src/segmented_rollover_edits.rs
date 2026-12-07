use solidcore::{
    Brep, EdgeId, Kernel, Point3, Vec3,
    blend::{
        fillet_executive::api::fillet_edges,
        fillet_geom::p1::{FilletBrep, FilletVertex, FilletVertexType},
    },
    curve::curve::Curve,
    error::EntityRef,
    geom::object::ObjectRef,
    intersect::point_class::PointClassType,
    mass::integrator::properties::{brep_area, brep_volume_default, face_area},
    nurbs::b_spline_surface::BSplineSurface,
    primitive::{api_curves::create_arc, api_primitives::create_box},
    query::api_queries::edge_closest_point,
    surface::surface::Surface,
    topology::{
        brep::{p2::is_manifold_solid, p3::{self, with_kernel_callbacks}, p9, p10::merge_curves_on_surface},
        edge, edgeuse::p1 as eu, loopuse::notify_ref,
    },
};
use std::error::Error;

const TOL: f64 = 1e-6;

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "rollover topology worker panicked")??;
    Ok(())
}

fn capture() -> Result<(), Box<dyn Error>> {
    for (name, z) in [("corner-low", 0.35), ("corner-high", 0.7), ("corner-missing", 1.3)] {
        observe_corner(name, z)?;
    }
    for (name, z) in [("divide-low", 1.2), ("divide-high", 3.7)] {
        observe_division(name, z)?;
    }
    Ok(())
}

fn observe_corner(name: &str, z: f64) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let mut body = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
    let id = find_edge(&k, &body, Point3::new(3., 0., 0.5))?;
    let use_ = eu::primary_edgeuse(&body, id)?.ok_or("missing target edge use")?;
    let origin = Point3::new(0., 0., z);
    let blend = Surface::from(BSplineSurface::create_bilinear_surface(
        origin, origin + Vec3::Y * 2., origin + Vec3::X * 3., origin + Vec3::Y * 2. + Vec3::X * 3.,
    )?);
    let mut pseudo = FilletBrep::new();
    let v = pseudo.brep_mut().add_vertex(Point3::ZERO)?;
    let mut spec = FilletVertex::new(&k, None);
    spec.set_fillet_vertex_type(FilletVertexType::CliffRailXEdge);
    spec.set_point_class(PointClassType::Edgeuse, Some(EntityRef::Edgeuse(use_)));
    pseudo.insert_fillet_vertex(v, spec);
    let result = pseudo.calc_cliff_rail_int_edge(&k, v, &body, &blend, TOL);
    if name == "corner-missing" {
        if result.is_ok() || pseudo.fillet_vertex(v)?.is_processed() {
            return Err("an off-edge corner was accepted".into());
        }
        row(name, [0.]);
        return Ok(());
    }
    result?;
    if !pseudo.fillet_vertex(v)?.is_processed() {
        return Err("the corner contact was not marked processed".into());
    }
    let point = pseudo.brep().vertex(v)?.point;
    let parameter = edge_closest_point(&k, &body, id, point)?.parameter;
    body.set_editing_enabled(true);
    let split = with_kernel_callbacks(&mut k, &mut body, |k, b, env| {
        let serial = b.notify_serial().expect("callback scope assigns the body serial");
        p9::make_vertex_split_edge(k, b, id, parameter, env, &|id, kind| ObjectRef {
            key: p3::topology_ref(serial, EntityRef::Edge(id)).key,
            type_code: kind,
        })
    })?;
    let [a, b] = split.edges.ok_or("missing split edge pieces")?;
    let p = body.vertex(split.vertex.ok_or("missing split vertex")?)?.point;
    let (lo, hi) = (edge::interval(&body, a)?, edge::interval(&body, b)?);
    row(name, [1., point.x, point.y, point.z, p.x, p.y, p.z, lo.length().min(hi.length()), lo.length().max(hi.length()),
        body.face_list().len() as f64, body.edges().len() as f64, body.vertices().len() as f64,
        f64::from(u8::from(is_manifold_solid(&body)?))]);
    Ok(())
}

fn observe_division(name: &str, z: f64) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let mut body = create_box(&mut k, Point3::ZERO, 4., 3., 5.)?;
    let guide = find_edge(&k, &body, Point3::new(0., 0., 2.5))?;
    let radius = 0.35;
    k.blend_face_log = Some(Default::default());
    fillet_edges(&mut k, &mut body, &[guide], radius, 1, 1, 1.)?;
    let log = k.blend_face_log.take().ok_or("missing face log")?;
    let round = log.last().first().ok_or("missing round face")?.face;
    let arc = Curve::from(create_arc(Point3::new(radius, radius, z), radius, 180., 270.)?);
    body.set_editing_enabled(true);
    k.context.set_doing_boolean(true);
    let result = with_kernel_callbacks(&mut k, &mut body, |k, b, env| merge_curves_on_surface(
        k, b, env, &|id, _| notify_ref(EntityRef::Edge(id)), round, TOL, std::slice::from_ref(&arc), None, false,
    ));
    k.context.set_doing_boolean(false);
    let (fragments, _) = result.map_err(|error| format!("{name}: {error:?}"))?;
    let [other] = fragments.as_slice() else { return Err("expected one added round fragment".into()); };
    let mut areas = [face_area(&k, &mut body, round, 1e-8)?, face_area(&k, &mut body, *other, 1e-8)?];
    areas.sort_by(f64::total_cmp);
    let divider = find_edge(&k, &body, arc.evaluate_point(&k, arc.natural_interval().mid())?)?;
    row(name, [body.face_list().len() as f64, body.edges().len() as f64, body.vertices().len() as f64,
        areas[0], areas[1], brep_area(&k, &mut body, 1e-8)?, brep_volume_default(&k, &mut body, 1e-8)?,
        edge::faces(&body, divider, None)?.len() as f64, f64::from(u8::from(is_manifold_solid(&body)?))]);
    Ok(())
}

fn find_edge(k: &Kernel, body: &Brep, target: Point3) -> Result<EdgeId, Box<dyn Error>> {
    for id in body.edges().ids() {
        let curve = edge::curve(body, id)?.ok_or("missing edge curve")?;
        if curve.evaluate_point(k, edge::interval(body, id)?.mid())?.distance(target) < TOL {
            return Ok(id);
        }
    }
    Err(format!("no edge near {target:?}").into())
}

fn row(name: &str, values: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
