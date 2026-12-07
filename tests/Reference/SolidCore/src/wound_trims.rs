use solidcore::eval::{Curve as EvalCurve, CurveEval, pcurve};
use solidcore_record::brep::{Curve, Curve2, Frame, Loop, Surface};
use solidcore_step::assembly::{Assembly, Bound, Kind};
use std::{error::Error, f64::consts::TAU};

type Vec3 = [f64; 3];

fn helix(height: f64, spans: usize, frame: &Frame, z: Vec3) -> (Curve, CurveEval) {
    let step = TAU / 6.;
    let w = (step / 2.).cos();
    let point = |theta: f64, r: f64, w: f64| {
        let xyz = |i| w * (frame.origin[i] + r*theta.cos()*frame.x_axis[i] +
            r*theta.sin()*frame.y_axis[i] + (height + 1.25*theta/TAU)*z[i]);
        [xyz(0), xyz(1), xyz(2), w]
    };
    let mut knots = vec![0.; 3];
    let mut homogeneous = vec![point(0., 4.2, 1.)];
    for i in 0..spans {
        homogeneous.push(point(step*(i as f64 + 0.5), 4.2/w, w));
        homogeneous.push(point(step*(i+1) as f64, 4.2, 1.));
        knots.extend([(i+1) as f64 / spans as f64; 2]);
    }
    knots.push(1.);
    let eval = CurveEval::new(&EvalCurve::RationalSpline { knots: knots.clone(), homogeneous: homogeneous.clone() }).unwrap();
    (Curve::RationalSpline { knots, homogeneous }, eval)
}

fn point(curve: &CurveEval, t: f64) -> Result<Vec3, Box<dyn Error>> {
    let p = curve.point(t).ok_or("edge point")?;
    Ok([p.x, p.y, p.z])
}

fn parameters(curve: &Curve2) -> solidcore::eval::Curve2 {
    match curve {
        Curve2::Spline { knots, points } => solidcore::eval::Curve2::Spline { knots: knots.clone(), points: points.clone() },
        Curve2::RationalSpline { knots, homogeneous } =>
            solidcore::eval::Curve2::RationalSpline { knots: knots.clone(), homogeneous: homogeneous.clone() },
    }
}

pub fn run() -> Result<(), Box<dyn Error>> {
    for (name, spans, range) in [
        ("short-strip", 12, [0., 1.]),
        ("long-strip", 66, [0., 1.]),
        ("clipped-strip-a", 66, [0.0176, 0.7958]),
        ("clipped-strip-b", 66, [0.0855, 0.877]),
    ] {
        observe(name, spans, range)?;
    }
    shared()?;
    Ok(())
}

fn oblique() -> (Frame, Vec3) {
    (Frame {
        origin: [141.1, 21.6, 20.6],
        x_axis: [-0.8782368178554358, -0.37189181212119427, 0.3006602265687502],
        y_axis: [0.2849778621323743, 0.0978993153874308, 0.9535215478116548],
    }, [-0.3840412866575928, 0.9230992385024953, 0.020002150346749625])
}

fn observe(name: &str, spans: usize, range: [f64; 2]) -> Result<(), Box<dyn Error>> {
    let mut assembly = Assembly::new(0.02, None);
    let (frame, z) = if spans == 12 {
        (Frame { origin: [0.; 3], x_axis: [1.,0.,0.], y_axis: [0.,1.,0.] }, [0.,0.,1.])
    } else {
        oblique()
    };
    let origin = frame.origin;
    let (low, l) = helix(0., spans, &frame, z);
    let (high, h) = helix(0.3, spans, &frame, z);
    let endpoints = [
        point(&l, range[0])?, point(&l, range[1])?, point(&h, range[1])?, point(&h, range[0])?,
    ];
    let v = endpoints.map(|p| assembly.add_vertex(p).unwrap());
    let lower = assembly.add_edge(10, low, range, [v[0],v[1]])?;
    let upper = assembly.add_edge(11, high, range, [v[3],v[2]])?;
    let right = assembly.add_edge(12, Curve::Line { start: endpoints[1], end: endpoints[2] }, [0.,1.], [v[1],v[2]])?;
    let left = assembly.add_edge(13, Curve::Line { start: endpoints[0], end: endpoints[3] }, [0.,1.], [v[0],v[3]])?;
    let face = assembly.add_face(20, Surface::Cylinder { frame, radius: 4.2 },
        vec![Bound::Edges(vec![lower, right, (upper.0,!upper.1), (left.0,!left.1)])], Some(0), true)?;
    let solid = assembly.finish(30, name.to_owned(), vec![vec![(face,true)]], Kind::Model)?;
    let captured = solid.brep.faces.first().ok_or("expected wound face")?;
    let Loop::Edges { edges } = &captured.loops[0] else { return Err("expected edge loop".into()); };
    let pieces: Vec<_> = edges.iter().filter_map(|use_| {
        let e = &solid.brep.edges[use_.edge as usize];
        matches!(&e.curve, Curve::RationalSpline { .. } | Curve::Spline { .. })
            .then(|| (e.interval, parameters(&use_.pcurve)))
    }).collect();
    let lower = |t: f64| -> Result<[f64; 2], Box<dyn Error>> {
        let xyz = point(&l, t)?;
        let height: f64 = (0..3).map(|i| (xyz[i] - origin[i]) * z[i]).sum();
        for ([a,b], pc) in &pieces {
            if *a <= t + 1e-14 && *b >= t - 1e-14 {
                let uv = pcurve::eval(pc, t.clamp(*a,*b)).ok_or("wound pcurve sample")?;
                if (uv[1] - height).abs() < 0.05 {
                    return Ok(uv);
                }
            }
        }
        Err(format!("missing lower pcurve of {name} at {t}").into())
    };
    let offset = lower(range[0])?[0];
    print!("{name}\t{:.17e}\t{:.17e}", range[0], range[1]);
    for i in 0..=32 {
        let t = if i == 32 { range[1] } else { range[0]+(range[1]-range[0])*i as f64/32. };
        let [u,v] = lower(t)?;
        print!("\t{:.17e}\t{v:.17e}",u-offset);
    }
    println!();
    Ok(())
}

fn shared() -> Result<(), Box<dyn Error>> {
    let (frame, z) = oblique();
    let mut assembly = Assembly::new(0.00002, None);
    let mut vertices = Vec::new();
    let mut positions = Vec::new();
    let mut helices = Vec::new();
    for i in 0..3 {
        let (curve, eval) = helix(0.3 * i as f64, 66, &frame, z);
        let ends = [point(&eval, 0.)?, point(&eval, 1.)?];
        let ids = [assembly.add_vertex(ends[0])?, assembly.add_vertex(ends[1])?];
        helices.push(assembly.add_edge(100 + i as u64, curve, [0., 1.], ids)?);
        vertices.push(ids);
        positions.push(ends);
    }
    let mut faces = Vec::new();
    for i in 0..2 {
        let left = assembly.add_edge(110 + 2 * i as u64, Curve::Line {
            start: positions[i][0], end: positions[i+1][0],
        }, [0., 1.], [vertices[i][0], vertices[i+1][0]])?;
        let right = assembly.add_edge(111 + 2 * i as u64, Curve::Line {
            start: positions[i][1], end: positions[i+1][1],
        }, [0., 1.], [vertices[i][1], vertices[i+1][1]])?;
        let reverse = |(edge, forward): (u32, bool)| (edge, !forward);
        let boundary = Bound::Edges(vec![helices[i], right, reverse(helices[i+1]), reverse(left)]);
        let face = assembly.add_face(120 + i as u64, Surface::Cylinder { frame: frame.clone(), radius: 4.2 },
            vec![boundary], Some(0), true)?;
        faces.push((face, true));
    }
    let solid = assembly.finish(130, "shared wound edge".to_owned(), vec![faces], Kind::Model)?;
    let mut split: Vec<_> = solid.brep.edges.iter().filter(|edge| edge.uses.len() == 2).collect();
    split.sort_by(|a, b| a.interval[0].total_cmp(&b.interval[0]));
    print!("shared-split\t{}\t{}\t{}\t{}", solid.brep.faces.len(), solid.brep.vertices.len(), solid.brep.edges.len(), split.len());
    for edge in split {
        let [a, b] = edge.interval;
        print!("\t{a:.17e}\t{b:.17e}");
        let [from, to] = edge.vertices;
        print!("\t{from}\t{to}");
        for vertex in [from, to] {
            for coordinate in solid.brep.vertices[vertex as usize].point {
                print!("\t{coordinate:.17e}");
            }
        }
        for occurrence in &edge.uses {
            let Loop::Edges { edges } = &solid.brep.faces[occurrence.face as usize].loops[occurrence.r#loop as usize] else {
                return Err("shared edge in a point loop".into());
            };
            let forward = edges[occurrence.position as usize].forward;
            print!("\t{}\t{}", occurrence.face, u8::from(forward));
        }
    }
    println!();
    Ok(())
}
