use solidcore::{blend, math, nurbs};
use solidcore::blend::fillet_section::interval::Ivl;
use solidcore::curve::{curve::Curve, line::Line};
use solidcore::geom::extent1d::Extent1d;
use solidcore::math::Vec3;
use solidcore::nurbs::{b_spline_curve::BSplineCurve, math::CPoint};

#[path = "../../../../.reference/solidcore-legacy/crates/solidcore/src/geom/expansion.rs"]
#[allow(dead_code)]
mod expansion;
mod geom {
    pub(crate) use crate::expansion;
    pub use solidcore::geom::{extent1d, tol};
}
mod curve {
    pub use solidcore::curve::curve;
}
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore/src/curve/native_affine.rs"]
mod native_affine;
use native_affine::{affine_projected_point_enclosure, exact_four_products_zero, of_line};

fn main() {
    let jump = Curve::from(BSplineCurve::from_nurb(nurbs::crv_basic::Curve::new(vec![
        CPoint::new(100., 0., 0., 1.), CPoint::new(1., 0., 0., 1.),
        CPoint::new(20., 0., 0., 2.), CPoint::new(10., 1., 0., 1.)
    ], 1, vec![0., 0., 1., 1., 2., 2.]).unwrap(), 3, true));
    for (name, t) in [("left-limit", 1.0_f64.next_down()), ("right-knot", 1.), ("end-knot", 2.),
        ("unequal-interior", 1.5), ("outside", 3.)] {
        distance(name, &jump, t, Vec3::ZERO, Vec3::Z);
    }
    let equal = Curve::from(BSplineCurve::from_nurb(nurbs::crv_basic::Curve::new(vec![
        CPoint::new(2., 4., 6., 2.), CPoint::new(10., 8., 6., 2.)
    ], 1, vec![0., 0., 1., 1.]).unwrap(), 3, true));
    distance("equal-weight", &equal, 0.25, Vec3::new(0., 0.5, 100.), Vec3::Z);

    let line = Curve::from(Line::infinite(Vec3::new(1., 2., 3.), Vec3::X * 2., 3, false));
    distance("line", &line, 0.5, Vec3::ZERO, Vec3::Z);
    let reversed = Curve::from(Line::infinite(Vec3::new(1., 2., 3.), Vec3::X * 2., 3, true));
    distance("reversed-line", &reversed, 0.5, Vec3::ZERO, Vec3::Z);
    let segment = Curve::from(Line::from_points(Vec3::new(1., 2., 3.), Vec3::new(5., 4., 3.), 3));
    for (name, curve) in [("segment-jet", &segment), ("line-jet", &line), ("reversed-jet", &reversed)] {
        let map = of_line(curve, Extent1d::from_min_max(0., 1.)).unwrap();
        let (point, derivative) = map.jet_over(Ivl::checked(0.25, 0.75));
        print!("{name}");
        for component in point.into_iter().chain(derivative) {
            print!("\t{:.17e}\t{:.17e}", component.lo, component.hi);
        }
        println!();
    }
    print!("signed-products");
    for x in [2.0_f64.powi(1000), 2.0_f64.powi(-480), 0.1, 1.0, f64::MAX, f64::MIN_POSITIVE / 2.] {
        let exact = exact_four_products_zero([(x, 2., false), (x, 3., false), (x, 4., true), (x, 1., true)]);
        let shifted = exact_four_products_zero([(x, 2., false), (x, 3., false), (x, 4., true), (x, 0., true)]);
        print!("\t{}\t{}", u8::from(exact), u8::from(shifted));
    }
    println!();
}

fn distance(name: &str, curve: &Curve, parameter: f64, target: Vec3, normal: Vec3) {
    match affine_projected_point_enclosure(curve, parameter, target, normal) {
        Some(bound) => println!("{name}\t1\t{:.17e}\t{:.17e}", bound.lo, bound.hi),
        None => println!("{name}\t0\t0\t0"),
    }
}
