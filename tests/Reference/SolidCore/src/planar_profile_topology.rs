use solidcore::{Kernel, eval::Frame, mass::integrator::properties::{brep_area, brep_volume_default}, math::Point2};
use solidcore::prism::{
    extrude::{extrude_region, symmetric_offset_intervals, symmetric_offset_probe_points},
    profile::{Loop2, PlacedSeg, ProfileRefusal, Region2, Seg2, check_regions, counterclockwise_sweep,
        curve_on_frame, largest_arc_sweep, seg_on_frame, smallest_arc_sweep},
    sheet::region_loops,
};
use std::f64::consts::{PI, TAU};

const XY: Frame = Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
const PLACED: Frame = Frame { origin: [4., -3., 5.], x_axis: [1., 0., 0.], y_axis: [0., 0.8, 0.6] };

pub(super) fn run() {
    let frame = PLACED;
    let k = Kernel::default();
    let p = std::array::from_fn(|i| v(i as f64 * 0.125, (i % 3) as f64));
    for (name, segment) in [
        ("line", line((1., 2.), (3., -1.))),
        ("arc", arc(v(2., -1.), 3.5, 0.7, 2.1)),
        ("arc-backwards", arc(v(2., -1.), 3.5, 0.7, -2.1)),
        ("conic", Seg2::Conic { a: v(1., 0.), apex: v(1., 1.), b: v(0., 1.), w: 0.8 }),
        ("bezier-nine", Seg2::Bezier { n: 9, p }),
    ] {
        let placed = seg_on_frame(&frame, -1.25, &segment).unwrap();
        let mut values = Vec::new();
        match placed {
            PlacedSeg::Line { a, b } => values.extend([0., a.x, a.y, a.z, b.x, b.y, b.z]),
            PlacedSeg::Arc { center, axis, reference, radius, start, end } => values.extend(
                [1., center.x, center.y, center.z, axis.x, axis.y, axis.z, reference.x, reference.y, reference.z, radius, start, end]),
            PlacedSeg::Nurbs { degree, points, knots } => {
                values.extend([2., degree as f64]);
                values.extend(points.into_iter().flatten());
                values.extend(knots);
            }
        }
        let curve = curve_on_frame(&k, &frame, -1.25, &segment).unwrap();
        let range = curve.natural_interval();
        for t in [range.min(), range.max()] {
            let point = curve.evaluate_point(&k, t).unwrap();
            values.extend([point.x, point.y, point.z]);
        }
        super::row(&format!("profile-lift-{name}"), values);
    }

    let zone = k.tolerances.zone_tol_3d;
    let r = 8.;
    let min = smallest_arc_sweep(r, zone);
    let max = largest_arc_sweep(r, zone);
    let cases = [min * 0.9, min * 1.1, TAU - 2. * zone / r, TAU - 0.5 * zone / r,
        TAU + 0.5 * zone / r, TAU + 2. * zone / r, -(TAU - 0.5 * zone / r), -PI / 3.];
    let mut windows = vec![min, max];
    for sweep in cases {
        let seg = arc(v(2., 1.), r, 0.5, sweep);
        match curve_on_frame(&k, &XY, 0.5, &seg) {
            Ok(curve) => {
                let range = curve.natural_interval();
                let first = curve.evaluate_point(&k, range.min()).unwrap();
                let last = curve.evaluate_point(&k, range.max()).unwrap();
                windows.extend([1., first.x, first.y, first.z, last.x, last.y, last.z]);
            }
            Err(_) => windows.push(0.),
        }
    }
    super::row("profile-lift-arc-window", windows);
    super::row("profile-ray-sweep", [
        counterclockwise_sweep(v(0., 0.), v(-1., 1e-8), v(-1., -1e-8)).unwrap(),
        counterclockwise_sweep(v(1., 1.), v(2., 1.), v(4., 1.)).unwrap(),
        counterclockwise_sweep(v(1., 1.), v(2., 1.), v(1., -2.)).unwrap(),
        f64::from(counterclockwise_sweep(v(1., 1.), v(1., 1.), v(2., 1.)).is_none()),
    ]);

    let repeated = polygon(&[(0.,0.), (3.,0.), (3.,3.), (0.,3.), (0.,0.), (-2.,0.), (-2.,-2.), (0.,-2.)]);
    let split = region_loops(&Region2 { outer: repeated, holes: vec![rect(0.5, 0.5, 1., 1.)] }, 1e-7).unwrap();
    let mut split_values = vec![split.material.len() as f64, split.holes.len() as f64];
    for lp in split.material.iter().chain(&split.holes) {
        split_values.extend([lp.signed_area().unwrap().value, lp.segs.len() as f64]);
        split_values.extend(lp.segs.iter().flat_map(|seg| [seg.start().x, seg.start().y]));
    }
    super::row("profile-topology-split", split_values);
    let admission = |outer| match check_regions([&Region2 { outer, holes: vec![] }].into_iter(), 1e-7, zone) {
        Ok(()) => 0., Err(ProfileRefusal::Budget) => 1., Err(ProfileRefusal::LineOrArc) => 2., Err(ProfileRefusal::FreeForm) => 3.,
    };
    super::row("profile-topology-admission", [
        admission(rect(0., 0., 2., 1.)), admission(Loop2 { segs: vec![] }),
        admission(Loop2 { segs: vec![line((0.,0.), (3.,2.))] }),
        admission(Loop2 { segs: vec![line((0.,0.), (0.,0.))] }),
        admission(Loop2 { segs: vec![arc(v(0., 0.), r, 0., TAU - 2. * zone / r)] }),
        admission(Loop2 { segs: vec![Seg2::Conic { a: v(0.,0.), apex: v(1.,2.), b: v(2.,0.), w: 0. }] }),
        admission(Loop2 { segs: vec![line((0.,0.), (1e9,0.))] }),
        admission(Loop2 { segs: vec![line((0.,0.), (1.,0.)); 8193] }),
    ]);

    let box_region = Region2 { outer: rect(0., 0., 4., 3.), holes: vec![] };
    solid("tilted-box", &frame, &box_region, -1., 2.);
    solid("annulus", &XY, &Region2 { outer: circle(3., 0.4, TAU), holes: vec![circle(1., -0.3, -TAU)] }, -0.5, 2.5);
    solid("semicircle", &XY, &Region2 { outer: Loop2 { segs: vec![arc(v(0., 0.), 2., 0., PI),
        line((-2.,0.), (2.,0.))] }, holes: vec![] }, 1., 3.);
    solid("rational", &XY, &Region2 { outer: Loop2 { segs: vec![
        line((-2., 0.), (2., 0.)), Seg2::Conic { a: v(2., 0.), apex: v(0., 3.), b: v(-2., 0.), w: 0.7 },
    ] }, holes: vec![] }, -1., 1.5);
    let mut kernel = Kernel::default();
    let invalid = Frame { x_axis: [1.00001, 0., 0.], ..XY };
    super::row("profile-prism-refusals", [
        f64::from(extrude_region(&mut kernel, &XY, &box_region, 2., 1.).is_err()),
        f64::from(extrude_region(&mut kernel, &invalid, &box_region, 1., 2.).is_err()),
    ]);
    let intervals = symmetric_offset_intervals(-2., 4.);
    let probes = symmetric_offset_probe_points([2., 3., -4.], [0., 0., 1.], -2., -8., 0.3);
    super::row("profile-prism-symmetric", intervals.into_iter().flat_map(|(a,b)| [a,b]).chain(probes.into_iter().flatten()));
}

fn solid(name: &str, frame: &Frame, region: &Region2, lo: f64, hi: f64) {
    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let mut body = extrude_region(&mut k, frame, region, lo, hi).unwrap_or_else(|err| panic!("{name}: {err}"));
    let area = brep_area(&k, &mut body, 1e-7).unwrap();
    let volume = brep_volume_default(&k, &mut body, 1e-7).unwrap();
    let exterior = body.infinite_region().unwrap();
    let solids = body.regions().iter().filter(|(id, region)| *id != exterior && region.is_void == 0).count();
    let (record, _) = solidcore_convert::brep::to_record(&mut k, &mut body).unwrap();
    let holes = record.faces.iter().map(|face| face.loops.len().saturating_sub(1)).sum::<usize>();
    super::row(&format!("profile-prism-{name}"), [area, volume, record.faces.len() as f64, record.edges.len() as f64,
        record.vertices.len() as f64, solids as f64, holes as f64]);
}

fn arc(center: Point2, radius: f64, start: f64, sweep: f64) -> Seg2 { Seg2::Arc { center, radius, start, sweep } }
fn circle(radius: f64, start: f64, sweep: f64) -> Loop2 { Loop2 { segs: vec![arc(v(0.,0.), radius, start, sweep)] } }
fn v(x: f64, y: f64) -> Point2 { Point2::new(x, y) }
fn line(a: (f64,f64), b: (f64,f64)) -> Seg2 { Seg2::Line { a: v(a.0,a.1), b: v(b.0,b.1) } }
fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop2 { polygon(&[(x0,y0), (x1,y0), (x1,y1), (x0,y1)]) }
fn polygon(points: &[(f64, f64)]) -> Loop2 {
    Loop2 { segs: points.iter().zip(points.iter().cycle().skip(1)).map(|(&a,&b)| line(a,b)).collect() }
}
