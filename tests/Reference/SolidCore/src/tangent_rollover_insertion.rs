#[allow(dead_code)]
#[path = "tangent_rollover_retrace.rs"]
mod retrace;

use solidcore::{
    Brep, FaceId, Kernel, Point3,
    blend::fillet_executive::api::fillet_edges,
    curve::curve::Curve,
    error::EntityRef,
    mass::integrator::properties::{brep_area, brep_volume_default},
    nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
    primitive::api_primitives::create_box,
    topology::{
        brep::{p2::is_manifold_solid, p3::with_kernel_callbacks, p10::merge_curves_on_surface},
        edge, face::p4 as face, loopuse::notify_ref,
    },
};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| run().map_err(|error| error.to_string()))?
        .join().map_err(|_| "tangent insertion worker panicked")??;
    Ok(())
}

fn run() -> Result<(), Box<dyn Error>> {
    for (key, backwards) in [("forward", false), ("backward", true)] {
        let mut k = Kernel::default();
        let mut body = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
        let guide = retrace::edge_at(&k, &body, Point3::new(1.5, 0., 1.))?;
        k.blend_face_log = Some(Default::default());
        fillet_edges(&mut k, &mut body, &[guide], 0.35, 1, 1, 1.)
            .map_err(|e| format!("{key} base round: {e:?}"))?;
        let log = k.blend_face_log.take().ok_or("missing round log")?;
        let round = log.last().first().ok_or("missing round face")?.face;
        let x = if backwards { 5. / 3. } else { 4. / 3. };
        // Build the reference in stages: the executive refuses the small side at the square end
        // with the diagonal already present. In the coplanar case the same solid can be split after rounding.
        let section = Curve::from(BSplineCurve::create_canonical(&CanonicalData {
            dim: 3, degree: 2, control_points: &[Point3::new(x, 0.35, 1.), Point3::new(x, 0., 1.), Point3::new(x, 0., 0.65)],
            form: BSplineCurveForm::Unspecified, knot_multiplicities: &[3, 3], knots: &[0., 1.],
            weights: Some(&[1., std::f64::consts::FRAC_1_SQRT_2, 1.]), trim: None, knot_type: KnotType::Unspecified,
        })?);
        partition(&mut k, &mut body, round, section)?;
        let mut top = None;
        for (id, _) in body.faces().iter() {
            let vertices = face::vertices(&body, id, None, false, None)?;
            if !vertices.is_empty() && vertices.iter().all(|&id| body.vertex(id).is_ok_and(|v| (v.point.z - 1.).abs() < 1e-9)) {
                top = Some(id);
                break;
            }
        }
        let endpoint = Point3::new(if backwards { 3. } else { 0. }, 0.55, 1.);
        let crease = Curve::from(BSplineCurve::create_line_segment(3, endpoint, Point3::new(x, 0.35, 1.))?);
        partition(&mut k, &mut body, top.ok_or("missing top face")?, crease)?;
        body.refresh_cached_topology();
        let mut samples = None;
        for id in body.edges().ids() {
            let curve = edge::curve(&body, id)?.ok_or("missing curve")?;
            let range = edge::interval(&body, id)?;
            let points = (0..=8).map(|i| curve.evaluate_point(&k, range.evaluate(f64::from(i) / 8.)))
                .collect::<solidcore::Result<Vec<_>>>()?;
            if points.iter().all(|p| (p.x - x).abs() < 1e-6 &&
                (p.distance(Point3::new(x, 0.35, 0.65)) - 0.35).abs() < 1e-6) {
                if samples.replace(points).is_some() { return Err("multiple rollover sections".into()); }
            }
        }
        let points = samples.ok_or("missing rollover section")?;
        let values = [body.face_list().len() as f64, body.edge_list().len() as f64, body.vertex_list().len() as f64,
            brep_area(&k, &mut body, 1e-8)?, brep_volume_default(&k, &mut body, 1e-8)?,
            f64::from(u8::from(is_manifold_solid(&body)?))];
        print!("{key}");
        for value in values { print!("\t{value:.17e}"); }
        for p in points { print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z); }
        println!();
    }
    Ok(())
}

fn partition(k: &mut Kernel, body: &mut Brep, face: FaceId, curve: Curve) -> Result<(), Box<dyn Error>> {
    body.set_editing_enabled(true);
    k.context.set_doing_boolean(true);
    let split = with_kernel_callbacks(k, body, |k, b, env| merge_curves_on_surface(
        k, b, env, &|id, _| notify_ref(EntityRef::Edge(id)), face, 1e-6, &[curve], None, false));
    k.context.set_doing_boolean(false);
    if split?.0.len() != 1 { return Err("expected two face fragments".into()); }
    Ok(())
}
