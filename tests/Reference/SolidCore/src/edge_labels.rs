use solidcore::{Kernel, eval::{CurveEval, pcurve::eval_d1}};
use solidcore_convert::{brep::{to_kernel_body, to_record}, curve, curve2};
use solidcore_record::brep::{Brep, Curve, Curve2, Frame, Loop, Surface};
use solidcore_tess::{MeshTolerance, plan};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut line = square();
    line.edges[0].nurbs = Some(Curve::Spline {
        knots: vec![2.0, 2.0, 6.0, 6.0],
        points: vec![[-0.5, 0.0, 0.0], [1.5, 0.0, 0.0]],
    });
    line.edges[0].interval = [3.0, 5.0];
    line_trim(&mut line).pcurve = Curve2::Spline {
        knots: vec![2.0, 2.0, 6.0, 6.0],
        points: vec![[-0.5, 0.0], [1.5, 0.0]],
    };
    println!("line-wide-pcurve\t{}", u8::from(line.validate().is_err()));
    line_trim(&mut line).pcurve = Curve2::Spline {
        knots: vec![3.0, 3.0, 5.0, 5.0],
        points: vec![[0.0, 0.0], [1.0, 0.0]],
    };

    for (name, record) in [("line", line), ("circle", disk(true)), ("ellipse", disk(false))] {
        record.validate()?;
        let edge = &record.edges[0];
        let kernel_curve = curve(edge.parameters())?;
        let evaluator = CurveEval::new(&kernel_curve)?;
        let Loop::Edges { edges } = &record.faces[0].loops[0] else { unreachable!() };
        let trim = curve2(&edges[0].pcurve);
        for (index, fraction) in [0.0, 0.2, 0.5, 0.8, 1.0].into_iter().enumerate() {
            let t = edge.interval[0] + fraction * (edge.interval[1] - edge.interval[0]);
            let (p, d) = evaluator.derivs(t).ok_or("edge sample failed")?;
            let (uv, duv) = eval_d1(&trim, t).ok_or("trim sample failed")?;
            println!("{name}-{index}\t{t:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}",
                p.x, p.y, p.z, d.x, d.y, d.z, uv[0], uv[1], duv[0], duv[1]);
        }
        let (planned, stats) = plan(&record, &MeshTolerance::chord(0.005), 7.0)?;
        let (mesh, refused) = planned.welded()?;
        if !stats.unmeshed.is_empty() || !refused.is_empty() {
            return Err(format!("Unmeshed {name} boundary: {:?}, {refused:?}", stats.unmeshed).into());
        }
        super::measure_mesh(&format!("{name}-mesh"), &mesh);

        let mut kernel = Kernel::default();
        let mut body = to_kernel_body(&mut kernel, &record, false)?;
        let (written, _) = to_record(&mut kernel, &mut body)?;
        let returned = &written.edges[0];
        let same_label = std::mem::discriminant(&returned.curve) == std::mem::discriminant(&edge.curve);
        println!("{name}-exchange\t{}\t{}\t{:.17}\t{:.17}",
            u8::from(same_label), u8::from(returned.nurbs.is_some()), returned.interval[0], returned.interval[1]);

        let mut invalid = record.clone();
        invalid.edges[0].interval[0] = -1.0;
        let outside = invalid.validate().is_err();
        invalid.edges[0] = edge.clone();
        invalid.edges[0].nurbs = Some(Curve::Line { start: [0.0; 3], end: [1.0, 0.0, 0.0] });
        let wrong_form = invalid.validate().is_err();
        invalid.edges[0] = edge.clone();
        invalid.edges[0].curve = edge.parameters().clone();
        let wrong_label = invalid.validate().is_err();
        println!("{name}-invalid\t{}\t{}\t{}", u8::from(outside), u8::from(wrong_form), u8::from(wrong_label));
    }
    Ok(())
}

fn square() -> Brep {
    let uv = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    let plane = Surface::Plane { origin: [0.0; 3], u_axis: [1.0, 0.0, 0.0], v_axis: [0.0, 1.0, 0.0] };
    super::planar_sheet(plane, [[-4.0, 4.0], [-4.0, 4.0]], uv, uv.map(|[u, v]| [u, v, 0.0]))
}

fn line_trim(record: &mut Brep) -> &mut solidcore_record::brep::OrientedEdge {
    let Loop::Edges { edges } = &mut record.faces[0].loops[0] else { unreachable!() };
    &mut edges[0]
}

fn disk(circle: bool) -> Brep {
    let mut record = square();
    let frame = Frame { origin: [0.0; 3], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] };
    let (x, y) = if circle { (2.0, 2.0) } else { (3.0, 1.5) };
    let label = if circle {
        Curve::Circle { frame, radius: x }
    } else {
        Curve::Ellipse { frame, radii: [x, y] }
    };
    let knots = vec![2.0, 2.0, 2.0, 4.0, 4.0, 6.0, 6.0, 8.0, 8.0, 10.0, 10.0, 10.0];
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let net = [[x, 0.0, 1.0], [x*h, y*h, h], [0.0, y, 1.0], [-x*h, y*h, h],
        [-x, 0.0, 1.0], [-x*h, -y*h, h], [0.0, -y, 1.0], [x*h, -y*h, h], [x, 0.0, 1.0]];
    record.vertices.truncate(1);
    record.vertices[0].point = [x, 0.0, 0.0];
    record.edges.truncate(1);
    let edge = &mut record.edges[0];
    edge.curve = label;
    edge.nurbs = Some(Curve::RationalSpline { knots: knots.clone(),
        homogeneous: net.map(|[a, b, w]| [a, b, 0.0, w]).to_vec() });
    edge.vertices = [0, 0];
    edge.interval = [2.0, 10.0];
    let Loop::Edges { edges } = &mut record.faces[0].loops[0] else { unreachable!() };
    edges.truncate(1);
    edges[0].pcurve = Curve2::RationalSpline { knots, homogeneous: net.to_vec() };
    record
}
