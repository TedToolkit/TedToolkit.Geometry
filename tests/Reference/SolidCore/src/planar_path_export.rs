use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};
use solidcore_ops::{export_geometry as geom, path_export::{self, DxfPathStyle, PathShape, PathVertex, ScalarEncoding}};
use solidcore_record::{Seg2, Vec2};

pub(super) fn run() {
    use DxfPathStyle::{Exact, Polyline};
    let encoding = ScalarEncoding { length: Some, dimensionless: Some, min_ellipse_ratio: 1e-12, turn_snap_radians: 1e-12 };
    let grid = ScalarEncoding { length: millesimal, dimensionless: millesimal, ..encoding };
    let limited = ScalarEncoding { length: |v| (v <= 10.).then_some(v), ..encoding };
    let o = p(0., 0.);
    let center = p(3., -2.);
    let elliptic = [
        conic(p(8.,-2.), p(8.,0.), p(3.,0.), FRAC_1_SQRT_2),
        conic(p(3.,0.), p(-2.,0.), p(-2.,-2.), FRAC_1_SQRT_2),
        conic(p(-2.,-2.), p(-2.,-4.), p(3.,-4.), FRAC_1_SQRT_2),
        conic(p(3.,-4.), p(8.,-4.), p(8.,-2.), FRAC_1_SQRT_2),
    ];
    let far = 2.0_f64.powi(52);
    let cubic = Seg2::Cubic { p0: o, p1: p(1.,4.), p2: p(5.,-1.), p3: p(6.,2.) };
    let path_cases: &[(&str, &[Seg2], bool, DxfPathStyle, ScalarEncoding)] = &[
        ("circle", &[arc(center, 3., 0., PI), arc(center, 3., 3. * PI, PI)], true, Polyline, encoding),
        ("elliptic-loop", &elliptic, true, Polyline, encoding),
        ("cw-arc", &[arc(center, 2., 0.2, -1.7)], false, Exact, encoding),
        ("mixed-closed", &[line(o, p(1.,0.)), cubic, line(p(6.,2.), o)], true, Polyline, encoding),
        ("fragmented", &[line(o, p(1.,0.)), line(p(1.+1e-12,0.), p(2.,0.))], true, Polyline, encoding),
        ("long-arc", &[arc(o, 5., 0., -1.5*PI)], false, Polyline, encoding),
        ("large-center", &[arc(p(far,far), 0.75, 0., FRAC_PI_2)], false, Polyline, encoding),
        ("grid-arc", &[arc(o, 1., 0., 0.001)], false, Polyline, grid),
        ("grid-line-refusal", &[line(o,p(1.,0.)), line(o,p(11.,0.))], false, Exact, limited),
        ("phase-refusal", &[arc(o, 1., 1e12, 0.7)], false, Exact, encoding),
        ("conic-fallback", &[conic(p(far+4.,0.),p(far+4.,2.),p(far+1.,2.),FRAC_1_SQRT_2)], false, Exact, encoding),
        ("ellipse-fallback", &[elliptic[0]], false, Exact, ScalarEncoding { min_ellipse_ratio: 0.5, ..encoding }),
        ("bezier", &[cubic], false, Exact, encoding),
        ("closed-polyline", &[line(o,p(2.,0.)), line(p(2.,0.),p(2.,3.)), line(p(2.,3.),o)], true, Polyline, encoding),
        ("refuse-prefit", &[cubic], false, DxfPathStyle::Arcs { tolerance_mm: 1e-7 }, encoding),
        ("bad-input", &[line(o,p(1.,0.)), arc(o, 2., 0., TAU+1e-6)], false, Exact, encoding),
    ];
    for &(name, pieces, closed, style, writer) in path_cases {
        let mut values = Vec::new();
        match path_export::path_shapes(pieces, closed, style, writer) {
            Ok(shapes) => {
                values.extend([1., shapes.len() as f64]);
                for shape in shapes {
                    append_shape(&mut values, shape);
                }
            }
            Err(e) => { values.extend([0., e.piece.map_or(-1., |v| v.0 as f64), e.piece.map_or(-1., |v| v.1 as f64)]); }
        }
        super::row(&format!("path-export-{name}"), values);
    }

    bounds("circle", geom::supporting_circle(p(1e12,-2.), 0.25));
    bounds("ellipse", geom::ellipse_bounds(center, p(4.,3.), 0.45, -0.4, 1.6));
    bounds("points", geom::point_bounds(&[p(1e30,-1e30),p(2e30,5.),p(3e30,2.)]));
    let open = [v(-1.,0.,1.), v(1.,0.,0.)];
    let closed = [v(-1.,0.,1.), v(1.,0.,-1.)];
    for (name, points, closed, vertices, work) in [
        ("open", open.as_slice(), false, usize::MAX, usize::MAX),
        ("closed", closed.as_slice(), true, usize::MAX, usize::MAX),
        ("diagonal", &[v(1.,2.,0.3),v(4.,9.,0.)], false, usize::MAX, usize::MAX),
        ("same-points", &[v(1.,2.,0.),v(1.,2.,0.)], false, usize::MAX, usize::MAX),
        ("duplicate-seam", &[v(1.,2.,0.),v(3.,4.,0.),v(1.,2.,0.)], true, usize::MAX, usize::MAX),
        ("terminal-bulge", closed.as_slice(), false, usize::MAX, usize::MAX),
        ("underflow", &[v(1.,2.,1e-180),v(3.,4.,0.)], false, usize::MAX, usize::MAX),
        ("budget", open.as_slice(), false, 2, 513),
        ("overturn", &[v(1.,2.,1.01),v(3.,4.,0.)], false, usize::MAX, usize::MAX),
    ] {
        bounds(name, geom::bulged_bounds(points.iter().copied(), points.len(), closed, vertices, work));
    }
    let mut values = Vec::new();
    for (from, to) in [(v(-1.,0.,1.), p(1.,0.)), (v(-1.,0.,-1.),p(1.,0.)), (v(2.,5.,0.),p(3.,9.))] {
        let result = path_export::bulged_edge_points(from, to).unwrap();
        values.push(result.len() as f64);
        for point in result { values.extend([point.x, point.y]); }
        let reconstructed = path_export::bulge_arc(from, to);
        if let Some(Seg2::Arc { center, radius, start, sweep }) = reconstructed {
            values.extend([1., center.x, center.y, radius, start, sweep]);
        } else {
            values.push(0.);
        }
    }
    super::row("path-export-bulged-extrema", values);
    let transform = geom::transformed_point(p(1e308, 1.), 2., p(-1e308, -6.)).unwrap();
    let axis = geom::scaled_axis(p(3., -5.), 1.5).unwrap();
    super::row("path-export-transforms", [
        transform.x, transform.y, axis.x, axis.y, geom::scaled_positive(-2., -3.).unwrap(),
        f64::from(geom::scaled_positive(1e-308, 1e-308).is_err()), f64::from(geom::arc_fields_finite(-f64::MAX,f64::MAX)),
        f64::from(geom::finite_degrees(f64::MAX)), f64::from(geom::axis_nonzero(p(1e-300,0.))),
        f64::from(geom::distinct_degrees(20.,380.)), f64::from(geom::distinct_degrees(350.,20.)),
    ]);
}

fn millesimal(v: f64) -> Option<f64> { Some((v * 1000.).round() / 1000.) }
fn p(x:f64,y:f64)->Vec2 { Vec2::new(x,y) }
fn v(x:f64,y:f64,b:f64)->PathVertex { PathVertex { at:p(x,y),bulge:b } }
fn line(a:Vec2,b:Vec2)->Seg2 { Seg2::Line{a,b} }
fn arc(center:Vec2,radius:f64,start:f64,sweep:f64)->Seg2 { Seg2::Arc{center,radius,start,sweep} }
fn conic(a:Vec2,apex:Vec2,b:Vec2,w:f64)->Seg2 { Seg2::Conic{a,apex,b,w} }
fn bounds(name:&str, result:Result<geom::Bounds,path_export::PathRefusal>) {
    let values = result.map_or(vec![0.], |b| vec![1., b.min.x, b.min.y, b.max.x, b.max.y]);
    super::row(&format!("export-bounds-{name}"), values);
}
fn append_shape(values:&mut Vec<f64>, shape:path_export::Shape) {
    match shape {
        PathShape::Line(a,b) => values.extend([0.,a.x,a.y,b.x,b.y]),
        PathShape::Circle { c,r } => values.extend([1.,c.x,c.y,r]),
        PathShape::Arc { c,r,a0,a1 } => values.extend([2.,c.x,c.y,r,a0,a1]),
        PathShape::Ellipse { c,major,ratio,t0,t1 } => values.extend([3.,c.x,c.y,major.x,major.y,ratio,t0,t1]),
        PathShape::Spline { degree,knots,ctrl,weights } => {
            values.extend([4.,f64::from(degree),ctrl.len() as f64]);
            values.extend(ctrl.into_iter().flat_map(|p| [p.x,p.y]));
            values.extend(knots);
            let weights = weights.unwrap_or_default();
            values.push(weights.len() as f64);
            values.extend(weights);
        }
        PathShape::BulgedPolyline { vertices,closed } => {
            values.extend([5.,f64::from(closed),vertices.len() as f64]);
            values.extend(vertices.into_iter().flat_map(|v| [v.at.x,v.at.y,v.bulge]));
        }
    }
}
