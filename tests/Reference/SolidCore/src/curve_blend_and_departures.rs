use std::error::Error;

use solidcore::{Kernel, Vec3};
use solidcore::curve::blend::{BlendEnd, Contact, End, blend_curve};
use solidcore::curve::curve::Curve;
use solidcore::geom::geom_utility::p2::ContinuityType;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore_ops::sweep::{loft_section_faces_back, polyline_plane_departures};

use super::{portable_sweep_faces::print_row, standalone_spline_construction::spline};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let a = line([0., 0., 0.], [10., 0., 0.])?;
    let b = line([20., 5., 0.], [30., 5., 0.])?;
    for (key, contact) in [("g0", Contact::G0), ("g1", Contact::G1), ("g2", Contact::G2)] {
        emit_blend(&k, key, end(&a, End::End, contact, 0.3), end(&b, End::Start, contact, 0.3))?;
    }
    let arc = Curve::from(spline(2, &[[10., 0., 0.], [10., 10., 0.], [0., 10., 0.]],
        &[0., 0., 0., 1., 1., 1.], &[1., std::f64::consts::FRAC_1_SQRT_2, 1.])?);
    let c = line([-10., 14., 0.], [-20., 14., 0.])?;
    emit_blend(&k, "arc-to-line", end(&arc, End::End, Contact::G2, 0.4), end(&c, End::Start, Contact::G1, 0.4))?;
    emit_blend(&k, "line-to-arc", end(&c, End::Start, Contact::G1, 0.15), end(&arc, End::End, Contact::G2, 0.65))?;
    let stub = Curve::from(spline(2, &[[0., 0., 0.], [0., 0., 0.], [10., 0., 0.]], &[0., 0., 0., 1., 1., 1.], &[])?);
    let to = end(&b, End::Start, Contact::G1, 0.3);
    emit_blend(&k, "stationary-g0", end(&stub, End::Start, Contact::G0, f64::NAN), to)?;
    let touching = line([10., 0., 0.], [20., 5., 0.])?;
    let invalid = [
        blend_curve(&k, &end(&stub, End::Start, Contact::G1, 0.3), &to).is_err(),
        blend_curve(&k, &end(&stub, End::Start, Contact::G2, 0.3), &to).is_err(),
        blend_curve(&k, &end(&a, End::End, Contact::G1, 0.3), &end(&touching, End::Start, Contact::G1, 0.3)).is_err(),
        blend_curve(&k, &end(&a, End::End, Contact::G1, 0.), &to).is_err(),
        blend_curve(&k, &end(&a, End::End, Contact::G1, f64::INFINITY), &to).is_err(),
    ];
    print_row("curve-blend-refusals", invalid.map(number));

    let z = [0., 0., 1.];
    let p = |x, height| [x, 0., height];
    let points = [p(0., 2.), p(1., -2.), p(2., 0.), p(3., 0.), p(4., 1.), p(5., 0.)];
    emit_departures("polyline-plane-crossing", &points, [0.; 3], z, 1e-9);
    let origin = [-1., 2., 4.];
    let tilted = [0., 0.6, 0.8];
    let p = |x, h| [origin[0] + x, origin[1] + h * 0.6, origin[2] + h * 0.8];
    let points = [p(0., 1.), p(1., 0.004), p(2., -0.003), p(3., -2.), p(4., 1.), p(5., 0.009), p(6., 0.2)];
    emit_departures("polyline-plane-tilted", &points, origin, tilted, 0.01);
    emit_departures("polyline-plane-single", &points[..1], origin, tilted, 0.01);

    let x = [1., 0., 0.];
    let y = [0., 1., 0.];
    let nz = [0., 0., -1.];
    let nx = [-1., 0., 0.];
    let o = [0.; 3];
    let m0 = [-15., 0., 5.];
    let m1 = [0., 15., 5.];
    print_row("loft-section-facing", [
        loft_section_faces_back(z, o, z, [3., 0., 10.]),
        loft_section_faces_back(z, o, nz, [3., 0., 10.]),
        loft_section_faces_back(z, o, z, [3., 0., -10.]),
        loft_section_faces_back(y, m0, nx, m1),
        loft_section_faces_back(y, m0, x, m1),
        loft_section_faces_back(z, o, nz, [5., 0., 0.]),
        loft_section_faces_back(z, o, nz, [0., 0., f64::NAN]),
    ].map(number));
    Ok(())
}

fn line(start: [f64; 3], end: [f64; 3]) -> Result<Curve, Box<dyn Error>> {
    Ok(Curve::from(BSplineCurve::create_line_segment(3, Vec3::from_array(start), Vec3::from_array(end))?))
}

fn end(curve: &Curve, end: End, contact: Contact, shape: f64) -> BlendEnd<'_> {
    BlendEnd { curve, end, contact, shape }
}

fn number(value: bool) -> f64 { u8::from(value) as f64 }

fn emit_blend(k: &Kernel, key: &str, a: BlendEnd<'_>, b: BlendEnd<'_>) -> Result<(), Box<dyn Error>> {
    let blend = blend_curve(k, &a, &b)?;
    let order = |continuity| match continuity {
        ContinuityType::Undefined | ContinuityType::Discontinuous => -1.,
        ContinuityType::C0 => 0.,
        ContinuityType::G1 | ContinuityType::G1R | ContinuityType::C1 => 1.,
        _ => 2.,
    };
    let mut row = vec![blend.degree as f64, order(blend.measured[0]), order(blend.measured[1])];
    for point in blend.control_points { row.extend([point.x, point.y, point.z]); }
    for t in [0., 0.23, 0.5, 0.71, 1.] {
        let points = blend.curve.evaluate(k, t, 2, t == 1., false)?;
        for p in &points[..3] { row.extend([p.x, p.y, p.z]); }
    }
    print_row(&format!("curve-blend-{key}"), row);
    Ok(())
}

fn emit_departures(key: &str, points: &[[f64; 3]], origin: [f64; 3], normal: [f64; 3], tol: f64) {
    let departures = polyline_plane_departures(points, origin, normal, tol);
    let mut row = vec![departures.len() as f64];
    for (index, [x, y, z]) in departures { row.extend([index as f64, x, y, z]); }
    print_row(key, row);
}
