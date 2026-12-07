use solidcore_ops::sweep::{LoftSection, match_loft_sections};
use solidcore_record::{Loop2, Plane, Seg2, Vec2, Vec3};
use std::{error::Error, f64::consts::TAU};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let p = Vec2::new;
    let rectangle = Loop2::polygon(&[p(-4., -2.), p(4., -2.), p(4., 2.), p(-4., 2.)]).segs;
    let folded = Loop2::polygon(&[p(0., 0.), p(6., 0.), p(6., 1.), p(1., 1.), p(1., 4.), p(6., 4.), p(6., 5.), p(0., 5.)]).segs;
    let curved = vec![
        Seg2::Line { a: p(-3., -2.), b: p(3., -2.) },
        Seg2::Conic { a: p(3., -2.), apex: p(4., 0.), b: p(3., 2.), w: 0.75 },
        Seg2::Cubic { p0: p(3., 2.), p1: p(2., 4.), p2: p(-2., 4.), p3: p(-3., 2.) },
        Seg2::Line { a: p(-3., 2.), b: p(-3., -2.) },
    ];
    let mut point_loop = rectangle.clone();
    point_loop.insert(0, Seg2::Line { a: p(-4., -2.), b: p(-4., -2.) });
    point_loop.insert(3, Seg2::Line { a: p(4., 2.), b: p(4., 2.) });
    let two = [0.24, 0.76];
    let three = [0.13, 0.32, 0.55];
    let three_other = [0.18, 0.58, 0.24];
    let back = Plane { origin: Vec3::new(3., -2., 20.), x: Vec3::X, y: Vec3::new(0., -1., 0.) };
    let turn = |a: f64, z: f64| Plane {
        origin: Vec3::new(0., 0., z), x: Vec3::new(a.cos(), a.sin(), 0.), y: Vec3::new(-a.sin(), a.cos(), 0.),
    };
    let tilt = Plane { origin: Vec3::new(8., 3., 30.), x: Vec3::X,
        y: Vec3::new(0., 0.7_f64.cos(), 0.7_f64.sin()) };
    let square = at(10., rectangle.clone());
    let one = at(0., arcs(p(2., -1.), 3., 0.7, &[1.], false));
    let split = at(20., arcs(p(0., 1.), 5., -0.8, &three, false));
    let flipped = LoftSection { plane: back, segs: arcs(p(0.4, -0.2), 2.5, 0.6, &two, true) };
    for (key, sections, limit) in [
        ("leading-circle", vec![one.clone(), square.clone(), flipped.clone()], 32),
        ("reflected-plane", vec![square.clone(), flipped], 32),
        ("non-star-loop", vec![at(0., folded), split.clone()], 32),
        ("bezier-conic-lead", vec![at(0., curved), LoftSection { plane: tilt, segs: split.segs.clone() }], 32),
        ("point-provenance", vec![at(0., point_loop), split.clone()], 32),
        ("circle-tie", vec![one.clone(), split.clone(), LoftSection { plane: turn(0.25, 40.),
            segs: arcs(p(-1., 2.), 6., -0.2, &three_other, true) }], 32),
        ("one-circle", vec![one.clone()], 32),
        ("overlap", vec![at(0., arcs(p(0., 0.), 4., 0.8, &three, false)),
            LoftSection { plane: turn(-0.4, 10.), segs: arcs(p(2., -1.), 5., 1.1, &three_other, false) }], 32),
        ("segment-limit", vec![one, square, split], 3),
        ("empty", vec![at(0., vec![])], 32),
    ] {
        emit_match(&format!("loft-circle-{key}"), &sections, limit, false)?;
    }
    noncircular()?;
    Ok(())
}

fn noncircular() -> Result<(), Box<dyn Error>> {
    let p = Vec2::new;
    let left = Loop2::polygon(&[p(0., 0.), p(40., 0.), p(40., 20.), p(0., 20.), p(0., 10.)]).segs;
    let right_points = [p(0., 0.), p(40., 0.), p(40., 10.), p(40., 20.), p(0., 20.)];
    let right = Loop2::polygon(&right_points).segs;
    let plain = Loop2::polygon(&[p(0., 0.), p(40., 0.), p(40., 20.), p(0., 20.)]).segs;
    let half = Loop2::polygon(&[p(0., 0.), p(20., 0.), p(40., 0.), p(40., 20.), p(0., 20.)]).segs;
    let thirds = Loop2::polygon(&[p(0., 0.), p(13., 0.), p(30., 0.), p(40., 0.), p(40., 20.), p(0., 20.)]).segs;
    let mut cubic = plain.clone();
    cubic[0] = Seg2::Cubic { p0: p(0., 0.), p1: p(0., 0.), p2: p(0., 0.), p3: p(40., 0.) };
    let mut conic = plain.clone();
    conic[0] = Seg2::Conic { a: p(0., 0.), apex: p(8., -10.), b: p(40., 0.), w: 2. };
    let mut reversed = right.clone();
    reversed.rotate_left(3);
    let a = std::f64::consts::PI / 6.;
    let tilted = LoftSection { plane: Plane { origin: Vec3::new(0., 0., 30.), x: Vec3::X, y: Vec3::new(0., a.cos(), a.sin()) }, segs: right.clone() };
    let back = LoftSection { plane: Plane { origin: Vec3::new(0., 0., 30.), x: Vec3::X, y: -Vec3::Y },
        segs: Loop2::polygon(&right_points.map(|q| p(q.x,-q.y))).segs };
    let line = |a, b| Seg2::Line { a, b };
    let arc_between = |center: Vec2, a: Vec2, b: Vec2| {
        let (x, y) = (a - center, b - center);
        let start = x.y.atan2(x.x);
        Seg2::Arc { center, radius: (x.x*x.x + x.y*x.y).sqrt(), start, sweep: (y.y.atan2(y.x) - start).rem_euclid(TAU) }
    };
    let tip = p(37., 7.5);
    let tip_profile = vec![line(p(0.,0.),p(25.,0.)), arc_between(p(25.,13.35),p(25.,0.),tip),
        arc_between(p(25.,1.65),tip,p(25.,15.)), line(p(25.,15.),p(0.,15.)), line(p(0.,15.),p(0.,0.))];
    let round = vec![line(p(-5.,20.),p(-5.,-5.)), line(p(-5.,-5.),p(35.4,-5.)),
        arc_between(p(35.4,7.5),p(35.4,-5.),p(35.4,20.)), line(p(35.4,20.),p(-5.,20.))];
    let long_side = Loop2::polygon(&[p(0.,0.), p(0.004,0.), p(4000.,0.), p(4000.,20.), p(0.,20.)]).segs;
    let short_side = Loop2::polygon(&[p(0.,0.), p(4.,0.), p(4.,20.), p(0.,20.)]).segs;
    for (key, sections, limit) in [
        ("straight-split", vec![at(0., left.clone()), at(30., right.clone())], 32),
        ("tilted", vec![at(0., left.clone()), tilted], 32),
        ("back-facing", vec![at(0., left.clone()), back], 32),
        ("phase", vec![at(0., left.clone()), at(30., reversed)], 32),
        ("carry-cubic", vec![at(0., cubic.clone()), at(10., plain.clone()), at(20., half.clone())], 32),
        ("carry-conic-twice", vec![at(0., conic), at(10., plain.clone()), at(20., thirds)], 32),
        ("curved-direct", vec![at(0., cubic), at(10., half)], 32),
        ("circle-between", vec![at(0., left.clone()), at(10., arcs(p(20.,10.), 12., 0.7, &[1.], false)),
            at(30., right.clone())], 32),
        ("round-tip", vec![at(0., tip_profile), at(15., round)], 32),
        ("minimum-edge", vec![at(0., long_side), at(10., short_side)], 32),
        ("limit", vec![at(0., left), at(30., right)], 5),
    ] {
        emit_match(&format!("loft-pair-{key}"), &sections, limit, false)?;
    }
    let polygon = |phase: usize| {
        let n = 2048;
        Loop2::polygon(&(0..n).map(|i| {
            let a = ((i + phase) % n) as f64 * TAU / n as f64;
            p(20. * a.cos(), 13. * a.sin())
        }).collect::<Vec<_>>()).segs
    };
    emit_match("loft-pair-banded-smooth", &[at(0., polygon(0)), at(10., polygon(379))], 2500, true)?;
    let divided = |counts: [usize; 4]| {
        let corners = [p(0.,0.), p(40.,0.), p(40.,20.), p(0.,20.)];
        let mut points = Vec::new();
        for (i, count) in counts.into_iter().enumerate() {
            let a = corners[i];
            let b = corners[(i + 1) % 4];
            for j in 0..count {
                let f = j as f64 / count as f64;
                points.push(p(a.x + (b.x-a.x)*f, a.y + (b.y-a.y)*f));
            }
        }
        Loop2::polygon(&points).segs
    };
    emit_match("loft-pair-banded-corners", &[at(0., divided([700,300,700,348])), at(10., divided([300,700,348,700]))],
        4500, true)?;
    Ok(())
}

fn emit_match(key: &str, sections: &[LoftSection], limit: usize, sampled: bool) -> Result<(), Box<dyn Error>> {
    let mut values = vec![];
    match match_loft_sections(sections, limit) {
            Ok(Some(result)) => {
                values.extend([1., result.len() as f64]);
                for section in result {
                    values.push(section.segs.len() as f64);
                    let n = section.segs.len();
                    for (i, (segment, from)) in section.segs.into_iter().zip(section.from).enumerate() {
                        if sampled && ![0, 1, n / 4, n / 2, 3 * n / 4, n - 1].contains(&i) {
                            continue;
                        }
                        match segment {
                            Seg2::Line { a, b } => values.extend([0., a.x, a.y, b.x, b.y]),
                            Seg2::Arc { center, radius, start, sweep } => {
                                values.extend([1., center.x, center.y, radius, start.cos(), start.sin(), sweep]);
                            }
                            Seg2::Conic { a, apex, b, w } => values.extend([2., a.x, a.y, apex.x, apex.y, b.x, b.y, w]),
                            Seg2::Cubic { p0, p1, p2, p3 } => {
                                values.extend([3., p0.x, p0.y, p1.x, p1.y, p2.x, p2.y, p3.x, p3.y]);
                            }
                            _ => return Err("unexpected loft segment".into()),
                        }
                        values.push(from.len() as f64);
                        values.extend(from.into_iter().map(|index| index as f64));
                    }
                }
            }
            Ok(None) => values.push(0.),
            Err(solidcore_ops::Error::Argument) => values.push(-1.),
            Err(error) => return Err(format!("{key}: {error:?}").into()),
        }
        print!("{key}");
        for value in values { print!("\t{value:.17e}"); }
        println!();
    Ok(())
}

fn at(z: f64, segs: Vec<Seg2>) -> LoftSection {
    LoftSection { plane: Plane { origin: Vec3::new(0., 0., z), ..Plane::XY }, segs }
}

fn arcs(center: Vec2, radius: f64, first: f64, shares: &[f64], clockwise: bool) -> Vec<Seg2> {
    let mut start = first;
    shares.iter().map(|&share| {
        let sweep = share * if clockwise { -TAU } else { TAU };
        let arc = Seg2::Arc { center, radius, start, sweep };
        start += sweep;
        arc
    }).collect()
}
