use solidcore::{Kernel, eval::CurveEval, mass::integrator::properties::brep_area};
use solidcore_convert::{brep::to_kernel_body, curve};
use solidcore_record::brep::{Brep, Curve, Curve2, Edge, EdgeUseRef, Frame, Loop, Natural, OrientedEdge, Surface, Vertex, check_interval};
use std::{error::Error, f64::consts::TAU};

pub fn run() -> Result<(), Box<dyn Error>> {
    let frame = Frame { origin: [0.0; 3], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] };
    let cases = [
        ("circle", Curve::Circle { frame: frame.clone(), radius: 2.0 }, [-0.75, 0.4]),
        ("ellipse", Curve::Ellipse { frame, radii: [3.0, 1.5] }, [2.0 * TAU - 0.6, 2.0 * TAU + 0.5]),
    ];
    for (name, source, interval) in cases {
        check_interval(&interval, source.natural())?;
        let support = curve(&source)?;
        let eval = CurveEval::new(&support)?;
        for (index, fraction) in [0.0, 0.25, 0.5, 0.75, 1.0].into_iter().enumerate() {
            let t = interval[0] + fraction * (interval[1] - interval[0]);
            let (p, d) = eval.derivs(t).ok_or("periodic conic evaluation failed")?;
            println!("{name}-{index}\t{t:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}",
                p.x, p.y, p.z, d.x, d.y, d.z);
        }
    }
    // The one-turn rule of analytic_records_are_unbounded_with_independent_frames.
    let remote = 1000.25;
    print!("interval");
    for range in [[-1.0, TAU - 1.0], [remote, remote + TAU], [remote, remote + TAU + 5e-10],
        [remote, remote + TAU + 2e-9], [0.0, 0.0], [0.0, TAU + 0.01]] {
        print!("\t{}", u8::from(check_interval(&range, Natural::Periodic).is_ok()));
    }
    println!();

    let uv = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    let plane = Surface::Plane { origin: [0.0; 3], u_axis: [1.0, 0.0, 0.0], v_axis: [0.0, 1.0, 0.0] };
    let mut sheet = super::planar_sheet(plane, [[0.0, 1.0], [0.0, 1.0]], uv, uv.map(|[x, y]| [x, y, 0.0]));
    sheet.edges[0].interval = [3.0, 5.0];
    sheet.edges[0].nurbs = Some(Curve::Spline {
        knots: vec![2.0, 2.0, 6.0, 6.0],
        points: vec![[-0.5, 0.0, 0.0], [1.5, 0.0, 0.0]],
    });
    print!("trim");
    for [a, b] in [[3., 5.], [3. + 4e-9, 5.], [3. + 6e-9, 5.], [3., 5. - 6e-9], [2., 6.]] {
        let Loop::Edges { edges } = &mut sheet.faces[0].loops[0] else { unreachable!() };
        edges[0].pcurve = Curve2::Spline { knots: vec![a, a, b, b], points: vec![[0.0, 0.0], [1.0, 0.0]] };
        print!("\t{}", u8::from(sheet.validate().is_ok()));
    }
    println!();
    let segment = angular_segment();
    segment.validate()?;
    let mut kernel = Kernel::default();
    let mut body = to_kernel_body(&mut kernel, &segment, false)?;
    let area = brep_area(&kernel, &mut body, 1e-7).map_err(|error| format!("Circular segment area: {error:?}"))?;
    let edge = &segment.edges[0];
    let support = curve(edge.parameters())?;
    let evaluator = CurveEval::new(&support)?;
    let (point, derivative) = evaluator.derivs(9.5).ok_or("Arc form evaluation failed")?;
    println!("form\t{:.17}\t{:.17}\t{area:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}",
        edge.interval[0], edge.interval[1], point.x, point.y, derivative.x, derivative.y);
    Ok(())
}

fn angular_segment() -> Brep {
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let start = [2.0 * h, -2.0 * h, 0.0];
    let end = [2.0 * h, 2.0 * h, 0.0];
    let knots = vec![8.0, 8.0, 8.0, 11.0, 11.0, 11.0];
    let net = vec![[start[0], start[1], 1.0], [2.0, 0.0, h], [end[0], end[1], 1.0]];
    let frame = Frame { origin: [0.0; 3], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] };
    let plane = Surface::Plane { origin: frame.origin, u_axis: frame.x_axis, v_axis: frame.y_axis };
    let mut record = super::planar_sheet(plane, [[-3.0, 3.0], [-3.0, 3.0]], [[0.0; 2]; 4], [[0.0; 3]; 4]);
    record.vertices = [start, end].map(|point| Vertex { point, tolerance: 1e-7 }).to_vec();
    let edge_use = |position| vec![EdgeUseRef { face: 0, r#loop: 0, position, upper: false }];
    record.edges = vec![
        Edge {
            curve: Curve::Circle { frame, radius: 2.0 },
            nurbs: Some(Curve::RationalSpline {
                knots: knots.clone(), homogeneous: net.iter().map(|[x, y, w]| [*x, *y, 0.0, *w]).collect(),
            }),
            interval: [8.0, 11.0], vertices: [0, 1], tolerance: 1e-7, uses: edge_use(0),
        },
        Edge {
            curve: Curve::Line { start: end, end: start },
            nurbs: None, interval: [0.0, 1.0], vertices: [1, 0], tolerance: 1e-7, uses: edge_use(1),
        },
    ];
    record.faces[0].loops = vec![Loop::Edges { edges: vec![
        OrientedEdge { edge: 0, forward: true, pcurve: Curve2::RationalSpline { knots, homogeneous: net } },
        OrientedEdge { edge: 1, forward: true, pcurve: Curve2::Spline {
            knots: vec![0.0, 0.0, 1.0, 1.0], points: vec![[end[0], end[1]], [start[0], start[1]]],
        }},
    ]}];
    record
}
