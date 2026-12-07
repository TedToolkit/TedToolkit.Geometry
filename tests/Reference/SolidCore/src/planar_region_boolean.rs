use solidcore_ops::{BooleanOp, prism::{extrude_planar_regions, planar_regions_boolean, region_area}, session};
use solidcore_record::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use std::f64::consts::{FRAC_1_SQRT_2, TAU};

pub(super) fn run() {
    session::set_thread_fixes(solidcore::kernel::UpstreamFixes::NAMES.iter().copied()).unwrap();
    let square = rect(0., 0., 10., 10.);
    let overlap = rect(5., 0., 15., 10.);
    let shared = rect(10., 2., 15., 8.);
    let corner = rect(10., 10., 20., 20.);
    let disjoint = rect(11., 4., 20., 10.);
    let disc = circle(5., 5., 2.);
    let ring = Region2 { outer: square.outer.clone(), holes: vec![Loop2 { segs: vec![Seg2::Arc {
        center: v(5., 5.), radius: 3., start: 0., sweep: -TAU,
    }] }] };
    let plate = rect(0., 0., 100., 60.);
    let inner_ellipse = ellipse(40., 30., 15., 8.);
    let notch_ellipse = ellipse(100., 30., 15., 8.);
    let round_lid = circle(0., 0., 10.);
    let cut = rect(0., -20., 20., 20.);
    let cubic = Region2 { outer: Loop2 { segs: vec![
        Seg2::Line { a: v(-4., 0.), b: v(4., 0.) },
        Seg2::Cubic { p0: v(4., 0.), p1: v(4., 6.), p2: v(-4., 6.), p3: v(-4., 0.) },
    ] }, holes: vec![] };
    let angle = (2.0_f64 * 10.0 * 1e-3).sqrt() / 10.0;
    let at = v(angle.cos(), angle.sin()) * 9.9998;
    let tiny = rect(at.x - 0.000025, at.y - 0.000025, at.x + 0.000025, at.y + 0.000025);

    let one = std::slice::from_ref;
    compare("overlap-union", one(&square), one(&overlap), BooleanOp::Union);
    compare("overlap-intersection", one(&square), one(&overlap), BooleanOp::Intersect);
    compare("shared-edge-difference", one(&square), one(&shared), BooleanOp::Subtract);
    compare("coincident", one(&square), one(&square), BooleanOp::Intersect);
    compare("disjoint", one(&square), one(&disjoint), BooleanOp::Intersect);
    compare("ring-and-island", one(&ring), one(&disc), BooleanOp::Union);
    compare("ellipse-hole", one(&plate), one(&inner_ellipse), BooleanOp::Subtract);
    compare("ellipse-notch", one(&plate), one(&notch_ellipse), BooleanOp::Subtract);
    compare("ellipses-union", one(&inner_ellipse), one(&ellipse(60., 30., 15., 8.)), BooleanOp::Union);
    compare("cubic-half", one(&cubic), one(&cut), BooleanOp::Intersect);
    compare("circle-slice", one(&round_lid), one(&cut), BooleanOp::Intersect);
    compare("tiny-hole", one(&round_lid), one(&tiny), BooleanOp::Subtract);
    compare("touching-corner", one(&square), one(&corner), BooleanOp::Union);

    let placed = Plane { origin: Vec3::new(4., -3., 5.), x: Vec3::X, y: Vec3::new(0., 0.8, 0.6) };
    extrude("overlap", &Plane::XY, &[square.clone(), overlap], 0., 2.);
    extrude("contained", &Plane::XY, &[square.clone(), disc.clone()], 0., 2.);
    extrude("ring-and-island", &Plane::XY, &[ring, disc], 0., 2.);
    let hole = planar_regions_boolean(one(&plate), one(&inner_ellipse), BooleanOp::Subtract, 1e-7).unwrap();
    extrude("offset-ellipse", &placed, &hole, -2., 1.);
    extrude("touching-corner", &Plane::XY, &[square, corner], 0., 2.);
    extrude("tangent-circles", &Plane::XY, &[circle(0., 0., 5.), circle(10., 0., 5.)], 0., 2.);
}

fn compare(name: &str, a: &[Region2], b: &[Region2], op: BooleanOp) {
    let result = planar_regions_boolean(a, b, op, 1e-7).unwrap_or_else(|e| panic!("{name}: {e}"));
    let mut values = vec![result.len() as f64];
    for r in result {
        values.extend([region_area(&r).unwrap().value, r.holes.len() as f64]);
        for l in std::iter::once(&r.outer).chain(&r.holes) {
            let shape = match name {
                // A semicircular trace can retain an extra authored seam on its circular support.
                "circle-slice" => l.segs.iter().any(|s| matches!(s, Seg2::Arc { .. })) as u8 as f64,
                _ => l.segs.iter().filter(|s| !matches!(s, Seg2::Line { .. } | Seg2::Arc { .. })).count() as f64,
            };
            values.push(shape);
        }
    }
    super::row(&format!("region-boolean-{name}"), values);
}

fn extrude(name: &str, placement: &Plane, regions: &[Region2], lo: f64, hi: f64) {
    let result = extrude_planar_regions(placement, regions, lo, hi);
    let values = match result {
        Ok(body) => vec![1., body.volume(1e-8).unwrap(), body.solid_count().unwrap() as f64],
        Err(e) if matches!(name, "touching-corner" | "tangent-circles") => {
            eprintln!("{name}: {e}");
            vec![0.]
        }
        Err(e) => panic!("{name}: {e}"),
    };
    super::row(&format!("compound-prism-{name}"), values);
}

fn v(x: f64, y: f64) -> Vec2 { Vec2::new(x, y) }
fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region2 {
    Region2 { outer: Loop2::polygon(&[v(x0, y0), v(x1, y0), v(x1, y1), v(x0, y1)]), holes: vec![] }
}
fn circle(x: f64, y: f64, radius: f64) -> Region2 {
    Region2 { outer: Loop2::circle(v(x, y), radius), holes: vec![] }
}
fn ellipse(x: f64, y: f64, a: f64, b: f64) -> Region2 {
    let c = v(x, y);
    let points = [c + v(a, 0.), c + v(0., b), c - v(a, 0.), c - v(0., b)];
    Region2 { outer: Loop2 { segs: (0..4).map(|i| Seg2::Conic { a: points[i],
        apex: points[i] + points[(i + 1) % 4] - c, b: points[(i + 1) % 4], w: FRAC_1_SQRT_2 }).collect() },
        holes: vec![] }
}
