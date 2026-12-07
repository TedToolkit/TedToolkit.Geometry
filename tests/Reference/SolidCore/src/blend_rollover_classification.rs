#[allow(dead_code)]
#[path = "cliff_rollover_rail.rs"]
mod guides;

mod objects {
    include!(concat!(env!("OUT_DIR"), "/rail_class_objects.rs"));
}

use solidcore::blend::fillet_classification::{FilletBody, FilletClassObject};
use solidcore::blend::fillet_geom::p1::{CornerLookup, FilletBrep, FilletCornerId, FilletCornerType, FilletGeom, FilletGeomType, FilletVertex};
use solidcore::blend::fillet_solver::p1::{test_manifold_tangent_rollover, FilletSolver, RetainedRailOwnership};
use solidcore::blend::fillet_solver::p5::RailClassificationContext;
use solidcore::curve::curve::Curve;
use solidcore::geom::attribute::AttributeStore;
use solidcore::geom::global_solver::SolverOperation;
use solidcore::intersect::curve_class::CurveClassification;
use solidcore::intersect::point_class::PointClassType;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::primitive::api_primitives::create_box;
use solidcore::query::face::p2::curve_on_classify;
use solidcore::topology::{edge, edgeuse::p1 as eu, edgeuse::p2 as eu2, face::p2 as face, loopuse, EdgeId, EdgeuseId, FaceId};
use solidcore::{Brep, Kernel, Point2, Point3};
use std::cell::Cell;
use std::error::Error;

const TOL: f64 = 1e-6;
const RETAINED: &[(f64, f64)] = &[(0.5, 0.6), (2.5, 0.6)];

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "rollover classification worker panicked")??;
    Ok(())
}

fn capture() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    for (key, first, second, corner, expected) in [
        ("inside", RETAINED, RETAINED, false, 0.),
        ("along-edge", &[(0.4, 0.), (2.7, 0.)][..], RETAINED, false, 0.),
        ("grazing", &[(0.3, 0.6), (1.5, 0.), (2.7, 0.6)][..], RETAINED, false, 1.),
        ("edge-to-face", &[(0.4, 0.), (1.1, 0.), (1.5, 0.6), (2.3, 0.6)][..], RETAINED, false, 0.),
        ("short-start", &[(-0.000025, 0.6), (1.5, 0.6)][..], RETAINED, false, 0.),
        ("short-end", &[(0.5, 0.6), (3.000030, 0.6)][..], RETAINED, false, 0.),
        ("segmented", &[(0.5, 0.6), (1.5, -0.3), (2.5, 0.6)][..], RETAINED, false, 1.),
        ("whole-first", &[(0.5, -0.5), (2.8, -0.5)][..], RETAINED, true, 2.),
        ("whole-second", RETAINED, &[(2.5, -0.5), (0.2, -0.5)][..], true, 2.),
        ("whole-right", &[(3.3, 0.4), (3.3, 1.7)][..], RETAINED, true, 2.),
        ("closed-loop", &[(0.5, -0.5), (3.5, -0.5), (3.5, 2.5), (-0.5, 2.5), (-0.5, -0.5), (0.5, -0.5)][..],
            &[(0.5, 0.4), (2.5, 0.4), (2.5, 1.6), (0.5, 1.6), (0.5, 0.4)][..], true, 2.),
        ("unclosed", &[(0.5, -0.5), (2.8, -0.5)][..], RETAINED, false, 3.),
    ] {
        let mut body = create_box(&mut k, Point3::ZERO, 3., 2., 1.)?;
        let front = guides::start_guide(&body, 0.)?;
        let face = eu::face(&body, front)?.ok_or("missing top face")?;
        let mut pseudo = FilletBrep::new();
        let first = make_rail(&k, &body, face, &mut pseudo, first)?;
        let second = make_rail(&k, &body, face, &mut pseudo, second)?;
        let mut geom = FilletGeom::new(&k, None, FilletGeomType::Default)?;
        geom.set_rail(0, Some(first));
        geom.set_rail(1, Some(second));
        let id = pseudo.add_geom(geom);
        let mut solver = FilletSolver::new(TOL, 1e-3, TOL);
        solver.fillet_geoms.push(id);
        let mut ctx = Context { closed: corner, queried: Cell::new(false) };
        let mut attrs = AttributeStore::default();
        let run = RetainedRailOwnership::with_context(&mut k, &mut pseudo, &mut attrs, |k, pseudo, owner|
            solver.test_roll_over_with_context(k, &mut body, pseudo, &mut ctx, &mut Vec::new(), owner));
        let kind = match run {
            Ok(()) => 0.,
            Err(error) => {
                let reason = format!("{error:?}");
                if reason.contains("does not meet itself") && ctx.queried.get() { 3. }
                else if reason.contains("solver without edge use") { if ctx.queried.get() { 2. } else { 1. } }
                else if reason.contains("a fillet entity the recovery needs") && !ctx.queried.get() { 1. }
                else { return Err(format!("{key}: {reason}").into()); }
            }
        };
        if kind != expected { return Err(format!("{key}: unexpected native decision {kind}").into()); }
        let mut values = vec![kind];
        for id in [first, second] {
            let cc = pseudo.fillet_edge(id)?.curve_class().ok_or("missing rail classification")?;
            values.push(cc.size() as f64);
            for part in cc.intervals() {
                let r = part.interval();
                values.extend([r.min(), r.max(), f64::from(u8::from(part.mid.point_class() != PointClassType::Unknown))]);
            }
        }
        if kind == 2. {
            let cc = pseudo.fillet_edge(first)?.curve_class().ok_or("missing first rail class")?;
            let off = if cc.at(0)?.mid.point_class() == PointClassType::Unknown { first } else { second };
            let rail = edge::curve(pseudo.brep(), off)?.ok_or("missing off-face rail")?;
            read_guide(&k, &mut body, face, front, rail, key == "whole-right", &mut values)?;
        }
        print!("{key}");
        for value in values { print!("\t{value:.17e}"); }
        println!();
    }
    Ok(())
}

struct Context { closed: bool, queried: Cell<bool> }

impl RailClassificationContext for Context {
    fn rail_curve(&self, edge: EdgeId) -> FilletClassObject { FilletClassObject::Curve(FilletBody::Pseudo, edge) }
    fn rail_mate_uv_curve(&self, _: &Brep, eu: EdgeuseId) -> Option<FilletClassObject> {
        Some(FilletClassObject::TrimCurve(FilletBody::Pseudo, eu))
    }
    fn classify(&mut self, k: &Kernel, b: &mut Brep, pseudo: &Brep, face: FaceId,
        cc: &mut CurveClassification<FilletClassObject>) -> solidcore::Result<()>
    {
        curve_on_classify(k, b, face, &objects::Objects::new(b, pseudo), true, cc, true, false, true).map(|_| ())
    }
    fn corner_type(&self, _: FilletCornerId) -> solidcore::Result<FilletCornerType> {
        self.queried.set(true);
        Ok(if self.closed { FilletCornerType::NByTwo } else { FilletCornerType::NByOne })
    }
    fn corner_blend_tests(&self, _: FilletCornerId) -> solidcore::Result<(bool, bool)> { Ok((self.closed, !self.closed)) }
    fn corners(&self) -> CornerLookup<'_> { CornerLookup::default() }
}

pub(crate) fn make_rail(k: &Kernel, body: &Brep, face: FaceId, fb: &mut FilletBrep, points: &[(f64, f64)]) -> Result<EdgeId, Box<dyn Error>> {
    let surface = body.face(face)?.surface.as_ref().ok_or(" missing rail support")?;
    let origin = surface.evaluate_point(k, Point2::new(0., 0.))?;
    let u = surface.evaluate_point(k, Point2::new(1., 0.))? - origin;
    let v = surface.evaluate_point(k, Point2::new(0., 1.))? - origin;
    let space: Vec<_> = points.iter().map(|&(x, y)| Point3::new(x, y, 1.)).collect();
    let chart: Vec<_> = space.iter().map(|&p| {
        let d = p - origin;
        Point3::new(d.dot(u) / u.dot(u), d.dot(v) / v.dot(v), 0.)
    }).collect();
    let a = fb.brep_mut().add_vertex(space[0])?;
    let b = fb.brep_mut().add_vertex(*space.last().ok_or("empty rail")?)?;
    for vertex in [a, b] { fb.insert_fillet_vertex(vertex, FilletVertex::new(k, Some(FilletCornerId(0)))); }
    let id = fb.make_fillet_edge(Some(a), Some(b), None)?;
    let curve = spline(3, &space)?;
    let data = fb.brep_mut().edge_mut(id)?;
    data.interval = curve.natural_interval();
    data.curve = Some(curve);
    fb.fillet_edge_mut(id)?.set_original_face(Some(face));
    let primary = eu::primary_edgeuse(fb.brep(), id)?.ok_or("missing rail use")?;
    let mate = eu::mate(fb.brep(), primary)?.ok_or("missing mate")?;
    fb.set_edgeuse_uv_curve(mate, Some(spline(2, &chart)?), false, true)?;
    Ok(id)
}

fn read_guide(k: &Kernel, b: &mut Brep, face_id: FaceId, filleted: EdgeuseId, rail: &Curve,
    toward_material: bool, out: &mut Vec<f64>)
    -> Result<(), Box<dyn Error>>
{
    let rail_jet = rail.evaluate(k, rail.natural_interval().min(), 1, true, true)?;
    let up = face::upward_faceuse(b, face_id)?.ok_or("missing guide faceuse")?;
    let loops = eu::faceuse_loopuses(b, up, false, None)?;
    let uses = loopuse::edgeuses(b, loops[0], None, None)?;
    let mut nearest = None;
    let mut distance = f64::INFINITY;
    for id in &uses {
        let edge_id = eu::edge(b, *id)?.ok_or("missing loop edge")?;
        if test_manifold_tangent_rollover(k, b, edge_id, 1e-3)?.0 { return Err("unexpected tangent guide".into()); }
        let curve = edge::curve(b, edge_id)?.ok_or("missing guide curve")?;
        let range = edge::interval(b, edge_id)?;
        let hit = curve.drop_point(k, &range, rail_jet[0], None, TOL, None, SolverOperation::Minimize)?;
        if hit.success && hit.distance < distance {
            let jet = curve.evaluate(k, hit.parameter, 1, true, true)?;
            distance = hit.distance;
            let direction = jet[1].unitize()?;
            nearest = Some((jet[0], if direction.dot(rail_jet[1]) > 0. { direction } else { -direction }));
        }
    }
    let (p, dir) = nearest.ok_or("missing nearest guide")?;
    let in_material = b.shell(eu::shell(b, filleted)?.ok_or("missing guide shell")?)?.region != b.infinite_region();
    let selected = if in_material != toward_material {
        eu::mate(b, filleted)?.ok_or("missing guide mate")?
    } else { filleted };
    let trim = !eu2::is_convex_radial_sector(k, b, selected, 10, false, 0.)?;
    out.extend([uses.len() as f64, f64::from(u8::from(trim)), p.x, p.y, p.z, dir.x, dir.y, dir.z]);
    Ok(())
}

fn spline(dim: u64, points: &[Point3]) -> solidcore::Result<Curve> {
    let knots: Vec<_> = (0..points.len()).map(|i| i as f64 / (points.len() - 1) as f64).collect();
    let mut mults = vec![1; points.len()];
    mults[0] = 2;
    mults[points.len() - 1] = 2;
    Ok(Curve::from(BSplineCurve::create_canonical(&CanonicalData {
        dim, degree: 1, control_points: points, form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &mults, knots: &knots, knot_type: KnotType::Unspecified, weights: None, trim: None,
    })?))
}
