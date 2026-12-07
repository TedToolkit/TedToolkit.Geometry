use solidcore::Kernel;
use solidcore::math::Point3;
use solidcore::curve::curve::Curve;
use solidcore::nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::{CPoint, NOW}};
use solidcore::primitive::api_curves::{create_arc, create_circle, create_line_segment};
use solidcore::primitive::api_trim_ops::create_planar_faces;
use solidcore::topology::brep::trim_extend::{extend_trim, extend_trim_through};
use std::error::Error;

type XY = [f64; 2];

pub fn run() -> Result<(), Box<dyn Error>> {
    let rectangle = [[0., 0.], [9., 0.], [9., 8.], [0., 8.]];
    let rect = polygon(&rectangle)?;
    for (i, key) in ["bottom", "right", "top", "left"].into_iter().enumerate() {
        sample(key, &rect, rectangle[i], rectangle[(i + 1) % 4], 5., None)?;
    }
    for (key, through) in [("through", [0., 13.]), ("through-miss", [3., 13.]), ("through-inside", [3., 4.])] {
        sample(key, &rect, rectangle[2], rectangle[3], 0., Some(through))?;
    }
    sample("invalid-distance", &rect, rectangle[2], rectangle[3], 0., None)?;
    let trapezoid = polygon(&[[0., 0.], [10., 0.], [7., 6.], [2., 6.]])?;
    sample("trapezoid", &trapezoid, [7., 6.], [2., 6.], 5., None)?;
    sample("crossed", &trapezoid, [7., 6.], [2., 6.], 7., None)?;
    let arch = [line([0., 0.], [10., 0.])?, line([10., 0.], [10., 5.])?,
        Curve::from(create_arc(point([5., 5.]), 5., 0., 180.)?), line([0., 5.], [0., 0.])?];
    sample("arc", &arch, [10., 5.], [0., 5.], 5., None)?;
    sample("parallel", &arch, [0., 5.], [0., 0.], 5., None)?;
    sample("curved-through", &arch, [10., 5.], [0., 5.], 0., Some([5., 15.]))?;
    let spline = crv_basic::Curve::new(vec![CPoint::new(10., 5., 0., NOW), CPoint::new(5., 7., 0., NOW),
        CPoint::new(0., 5., 0., NOW)], 2, vec![0., 0., 0., 1., 1., 1.])?;
    let spline_arch = [line([0., 0.], [10., 0.])?, line([10., 0.], [10., 5.])?,
        Curve::from(BSplineCurve::from_nurb(spline, 3, false)), line([0., 5.], [0., 0.])?];
    sample("spline-fit", &spline_arch, [10., 5.], [0., 5.], 5., None)?;
    let quarter = [line([0., 0.], [10., 0.])?, Curve::from(create_arc(point([0., 0.]), 10., 0., 90.)?),
        line([0., 10.], [0., 0.])?];
    sample("tangent-link", &quarter, [0., 0.], [10., 0.], 5., None)?;
    let mut holed = rect;
    holed.extend(polygon(&[[2., 2.], [2., 4.], [4., 4.], [4., 2.]])?);
    sample("hole", &holed, [9., 8.], [0., 8.], 5., None)?;
    let circle = [Curve::from(create_circle(point([0., 0.]), 4.)?)];
    sample("closed-circle", &circle, [4., 0.], [4., 0.], 5., None)?;
    Ok(())
}

fn point([x, y]: XY) -> Point3 { Point3::new(x, y, 0.) }

fn polygon(points: &[XY]) -> Result<Vec<Curve>, Box<dyn Error>> {
    points.iter().zip(points.iter().cycle().skip(1)).map(|(&a, &b)| line(a, b)).collect()
}

fn line(a: XY, b: XY) -> Result<Curve, Box<dyn Error>> {
    Ok(Curve::from(create_line_segment(point(a), point(b))?))
}

fn sample(key: &str, curves: &[Curve], first: XY, last: XY, distance: f64, through: Option<XY>) -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    let source = create_planar_faces(&mut kernel, curves)?;
    let face = source.face_list()[0];
    let at = |p: Point3, [x, y]: XY| (p.x - x).abs() < 1e-9 && (p.y - y).abs() < 1e-9;
    let picked = source.edge_list().iter().copied().find(|&id| {
        let [a, b] = source.edge(id).unwrap().vertices;
        let p = source.vertex(a).unwrap().point;
        let q = source.vertex(b).unwrap().point;
        (at(p, first) && at(q, last)) || (at(p, last) && at(q, first))
    }).ok_or("Missing picked edge")?;
    let extension = match through {
        Some(p) => extend_trim_through(&mut kernel, &source, face, picked, point(p)),
        None => extend_trim(&mut kernel, &source, face, picked, distance),
    };
    let Ok(result) = extension else {
        println!("{key}\t0");
        return Ok(());
    };
    let body = &result.brep;
    let moved = result.edges.iter().find(|&&(id, _)| id == picked).ok_or("Missing edge map")?.1;
    let mut ends = body.edge(moved)?.vertices.map(|v| body.vertex(v).unwrap().point);
    ends.sort_by(|p, q| p.x.total_cmp(&q.x).then_with(|| p.y.total_cmp(&q.y)));
    print!("{key}\t1\t{}\t{}\t{}\t{}", body.vertex_list().len(), body.edge_list().len(), result.edges.len(), result.added.len());
    for p in ends { print!("\t{:.17e}\t{:.17e}", p.x, p.y); }
    let p = body.vertex_list().iter().map(|&v| body.vertex(v).unwrap().point);
    let bounds = p.fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY],
        |[x0, y0, x1, y1], p| [x0.min(p.x), y0.min(p.y), x1.max(p.x), y1.max(p.y)]);
    for x in bounds { print!("\t{x:.17e}"); }
    println!();
    Ok(())
}
