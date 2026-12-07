use solidcore_ops::conic_projection::{Projection, project_fit};
use solidcore_ops::fit_projection::{fit_beziers, fit_splines};
use solidcore_ops::spline_projection::PlanarSpline;
use solidcore_record::{Plane, Vec2, Vec3};

pub(super) fn run() {
    let natural = [v(0., 0.), v(3., 2.), v(1., 3.), v(5., -1.), v(-2., -2.), v(2., 0.)];
    let periodic = [v(0., 0.), v(4., 0.), v(5., 3.), v(1., 5.), v(-1., 2.), v(0., 0.)];
    for (name, points, closed) in [("natural", &natural, false), ("periodic", &periodic, true)] {
        let spans = fit_beziers(points, closed).unwrap();
        super::row(&format!("fit-planar-{name}"), spans.into_iter().flatten().flat_map(|p| [p.x, p.y]));
    }
    let fallback = [v(1e9, 0.), v(0., 0.), v(0., 0.), v(3., 2.)];
    for (name, points, closed, limit) in [
        ("natural-5", &natural[..], false, 5), ("periodic-6", &periodic[..], true, 6), ("fallback", &fallback[..], false, 7),
    ] {
        write_splines(name, fit_splines(points, closed, limit).unwrap());
    }

    let source = Plane { origin: Vec3::new(3., -2., 1.), x: Vec3::X, y: Vec3::new(0., 0.8, 0.6) };
    let target = Plane { origin: Vec3::new(1., -2., 0.5), ..Plane::XY };
    let projected = project_fit(&source, &target, &periodic, true, 6, true, 1e6).unwrap();
    write_splines("projected", projected.into_iter().map(|p| match p {
        Projection::Spline { spline, .. } => spline,
        _ => panic!("expected a full-rank projected spline"),
    }).collect());

    let projected = project_fit(&Plane::XZ, &Plane::XY, &natural, false, 4, true, 1e6).unwrap();
    let [Projection::Line(a, b)] = projected.as_slice() else { panic!("expected one merged line image") };
    super::row("fit-planar-edge-on", [a.x.min(b.x), a.x.max(b.x), a.y, b.y]);
    super::row("fit-planar-invalid", [
        fit_splines(&natural, true, 8).is_err(),
        fit_splines(&[v(0., 0.), v(1., 0.), v(1., 0.), v(0., 1.), v(0., 0.)], true, 8).is_err(),
        fit_splines(&natural, false, 3).is_err(),
        fit_splines(&[v(0., 0.)], false, 8).is_err(),
    ].map(f64::from));
}

fn write_splines(case: &str, pieces: Vec<PlanarSpline>) {
    let mut data = vec![pieces.len() as f64];
    for p in pieces {
        data.push(p.points.len() as f64);
        data.extend(p.knots);
        data.extend(p.points.into_iter().flat_map(|p| [p.x, p.y]));
    }
    super::row(&format!("fit-planar-{case}"), data);
}

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}
