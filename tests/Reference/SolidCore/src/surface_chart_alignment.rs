use solidcore::eval::{Curve, CurveEval, Frame, Surface, form};
use solidcore_record::brep::{Curve as RecordCurve, Curve2, Frame as RecordFrame, Loop, Surface as RecordSurface};
use solidcore_step::assembly::{Assembly, Bound, Kind};
use std::{error::Error, f64::consts::{FRAC_PI_2, TAU}};

pub fn run() -> Result<(), Box<dyn Error>> {
    let torus = Surface::Torus { frame: frame([0.; 3]), major_radius: 2.5, minor_radius: 1.8, tube_start: 0.0 };
    let q = |v, tol| form::tube_quarters(&torus, [[0., FRAC_PI_2], v], tol).unwrap();
    let seam = 1.910_828_950_980_659_5;
    print!("tube-counts");
    for k in 0..4 {
        let start = seam + f64::from(k) * FRAC_PI_2;
        let on = f64::from(k) * FRAC_PI_2;
        print!("\t{}\t{}\t{}", q([start, start + TAU], 1e-7), q([-start, TAU - start], 1e-7), q([on, on + TAU], 0.0));
    }
    let near = FRAC_PI_2 - 1e-9;
    let short = FRAC_PI_2 - 1e-5;
    println!("\t{}\t{}\t{}\t{}\t{}", q([0., TAU * (1. + 0.5e-9)], 0.), q([near, near + TAU], 1e-6),
        q([short, short + TAU], 1e-6), q([seam, seam + 2. * FRAC_PI_2], 1e-7), q([0., 2. * FRAC_PI_2], 0.));

    let cylinder = Surface::Cylinder { frame: frame([1., 2., 3.]), radius: 21.2 };
    print!("snap");
    for start in [TAU - 2e-12, -2.2e-12, TAU + 2e-12] {
        let (_, [u, _]) = form::surface_within(&cylinder, [[start, start + TAU], [0., 10.]], 2e-5).ok_or("snap")?;
        print!("\t{}\t{}", u[0], u[1]);
    }
    println!();
    let handed = 0.63_f64;
    let (s, c) = handed.sin_cos();
    let reverse = Curve::Circle { frame: Frame { origin: [0., 0., 3.], x_axis: [c, s, 0.], y_axis: [s, -c, 0.] }, radius: 2. };
    edge("axis-opposed", &reverse, [-0.5, 0.75], &[frame([0.; 3])], &[])?;

    let begin = 0.5;
    let end = 6.55;
    let original_phase = 0.1;
    let desired = original_phase + end - TAU;
    let torus = Surface::Torus { frame: frame([0.; 3]), major_radius: 5.0, minor_radius: 1.5, tube_start: original_phase };
    let at = |angle: f64| {
        let (s, c) = angle.sin_cos();
        Frame { origin: [5., 0., 0.], x_axis: [c, 0., s], y_axis: [-s, 0., c] }
    };
    let ring = Curve::Circle { frame: at(0.7), radius: 1.5 };
    let pipe = at(desired);
    edge("tube", &ring, [-0.6, 0.4], &[], &[torus.clone()])?;
    edge("axis-preference", &ring, [-0.6, 0.4], &[frame([0.; 3]), pipe.clone()], &[torus.clone()])?;
    let begin_torus = form::tube_turned(&torus, begin).ok_or("begin phase")?;
    let end_torus = form::tube_turned(&torus, end - TAU).ok_or("end phase")?;
    let begin_ok = form::tube_on_grid(&ring, [-0.6, 0.4], &pipe, &begin_torus, 1e-8) == Some(true);
    let end_ok = form::tube_on_grid(&ring, [-0.6, 0.4], &pipe, &end_torus, 1e-8) == Some(true);
    let Surface::Torus { tube_start, .. } = end_torus else { unreachable!() };
    println!("tube-end\t{}\t{}\t{tube_start:.17}\t{:.17}\t{TAU:.17}", u8::from(begin_ok), u8::from(end_ok), begin - (end - TAU));

    let revolved = Surface::PlacedRevolution {
        profile: Box::new(Curve::Spline { knots: vec![0., 0., 1., 1.], points: vec![[0., 0., 0.], [2., 0., 1.]] }),
        origin: [0.; 3], axis: [0., 0., 1.],
        matrix: [[-2., 0., 0., 0.], [1., 2., 0., 0.], [0., 0., 3., 0.], [4., -1., 2., 1.]],
        forward: false,
    };
    let f = form::frame_of(&revolved).ok_or("revolution frame")?;
    print!("revolution-frame");
    vec3(f.origin);
    vec3(f.x_axis);
    vec3(f.y_axis);
    println!();
    joined()?;
    Ok(())
}

fn frame(origin: [f64; 3]) -> Frame {
    Frame { origin, x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] }
}

fn record_frame(origin: [f64; 3], reversed: bool) -> RecordFrame {
    RecordFrame { origin, x_axis: [1., 0., 0.], y_axis: [0., if reversed { -1. } else { 1. }, 0.] }
}

fn vec3(values: [f64; 3]) {
    for value in values { print!("\t{value:.17}"); }
}

fn edge(name: &str, circle: &Curve, bounds: [f64; 2], frames: &[Frame], tori: &[Surface]) -> Result<(), Box<dyn Error>> {
    let (label, interval, support) = form::edge_on(circle, bounds, frames, tori, 1e-8).ok_or("align edge")?;
    let Curve::Circle { frame, .. } = label else { return Err("not a circle".into()) };
    let (curve, [a, b]) = support.ok_or("expected a form")?;
    print!("{name}\t{:.17}\t{:.17}\t{a:.17}\t{b:.17}", interval[0], interval[1]);
    vec3(frame.x_axis);
    vec3(frame.y_axis);
    let eval = CurveEval::new(&curve)?;
    for s in [a, a + (b - a) * 0.37, b] {
        let (p, d) = eval.derivs(s).ok_or("evaluate circle form")?;
        vec3([p.x, p.y, p.z]);
        vec3([d.x, d.y, d.z]);
    }
    println!();
    Ok(())
}

fn joined() -> Result<(), Box<dyn Error>> {
    // Two cylinder patches with opposite axis orientations and one shared circular arc.
    let mut assembly = Assembly::new(1e-7, None);
    let (a, b) = (0.4_f64, 6.55_f64);
    let point = |u: f64, z| [2. * u.cos(), 2. * u.sin(), z];
    let mut rings = Vec::new();
    let mut vertices = Vec::new();
    for z in [0., 1., 2.] {
        let (left, right) = (assembly.add_vertex(point(a, z))?, assembly.add_vertex(point(b, z))?);
        vertices.push([left, right]);
        rings.push(assembly.add_edge(10 + rings.len() as u64, RecordCurve::Circle { frame: record_frame([0., 0., z], false), radius: 2. },
            [a, b], [left, right])?);
    }
    let opposite = |(e, f): (u32, bool)| (e, !f);
    let mut faces = Vec::new();
    for i in 0..2 {
        let bottom = i as f64;
        let top = bottom + 1.;
        let mut side = |angle, which| assembly.add_edge(30 + (i * 2 + which) as u64,
            RecordCurve::Line { start: point(angle, bottom), end: point(angle, top) }, [0., 1.],
            [vertices[i][which], vertices[i + 1][which]]);
        let left = side(a, 0)?;
        let right = side(b, 1)?;
        let loop_edges = vec![rings[i], right, opposite(rings[i + 1]), opposite(left)];
        let (z, flip) = if i == 0 { (0., false) } else { (2., true) };
        faces.push(assembly.add_face(50 + i as u64, RecordSurface::Cylinder {
            frame: record_frame([0., 0., z], flip), radius: 2.,
        }, vec![Bound::Edges(loop_edges)], Some(0), true)?);
    }
    let body = assembly.finish(60, "coaxial patches".into(), vec![faces.into_iter().map(|f| (f, true)).collect()], Kind::Model)?;
    print!("common-frame");
    for (i, face) in body.brep.faces.iter().enumerate() {
        let RecordSurface::Cylinder { frame, .. } = &face.surface else { return Err("expected a cylinder".into()) };
        print!("\t{}", body.face_origin[i]);
        vec3(frame.x_axis);
        vec3(frame.y_axis);
    }
    println!();
    print!("common-grid");
    for face in &body.brep.faces {
        let Some(RecordSurface::RationalSpline { u_knots, .. }) = &face.nurbs else { return Err("expected a cylindrical form".into()) };
        print!("\t{:.17}\t{:.17}\t{:.17}\t{:.17}", face.domain[0][0], face.domain[0][1], u_knots[0], u_knots.last().unwrap());
    }
    println!();
    let shared = body.brep.edges.iter().position(|e| e.uses.len() == 2).ok_or("shared edge")?;
    print!("common-trims");
    for face in &body.brep.faces {
        let Loop::Edges { edges } = &face.loops[0] else { return Err("expected edge loop".into()) };
        let trim = edges.iter().find(|edge| edge.edge as usize == shared).ok_or("shared trim")?;
        let Curve2::Spline { knots, points } = &trim.pcurve else { return Err("shared trim is not straight".into()) };
        for value in knots.iter().chain(points.iter().flatten()) { print!("\t{value:.17}"); }
    }
    println!();
    Ok(())
}
