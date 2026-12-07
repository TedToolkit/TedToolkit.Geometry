// Replays the retained source intervals used by WR-34 and a nested reversed trim.
use solidcore::{
    curve::{composite_curve::p1::CompositeCurve, curve::Curve, line::Line},
    geom::{extent1d::Extent1d, vector3d::Vec3},
    nurbs::b_spline_curve::BoundingBoxRequest,
    Kernel,
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let open = CompositeCurve::with_curves(3, vec![
        line(0., 0., 2., 0., 5., 7.)?,
        line(2., 0., 2., 3., 0., 3.)?,
    ], false, None, None)?;
    write_bounds(&k, "wr34-crossed-join", &open, 6.5, 8.5)?;

    let nested = CompositeCurve::with_curves(3, vec![
        line(2., 3., 0., 3., 20., 22.)?,
        line(2., 0., 2., 3., 10., 13.)?,
    ], false, Some(&[false, false]), None)?;
    let frame = CompositeCurve::with_curves(3, vec![
        line(-2., 0., 2., 0., 5., 9.)?,
        Curve::from(nested),
        line(0., 3., 0., -2., 2., 7.)?,
    ], false, Some(&[true, false, true]), None)?;
    write_bounds(&k, "trimmed-rectangle", &frame, 7., 17.)?;
    Ok(())
}

fn line(x0: f64, y0: f64, x1: f64, y1: f64, low: f64, high: f64) -> Result<Curve, Box<dyn Error>> {
    let range = Extent1d::from_min_max(low, high);
    Ok(Curve::from(Line::create_line_segment(3, Vec3::new(x0, y0, 0.), Vec3::new(x1, y1, 0.), Some(&range))?))
}

fn write_bounds(k: &Kernel, key: &str, curve: &CompositeCurve, low: f64, high: f64) -> Result<(), Box<dyn Error>> {
    let range = Extent1d::from_min_max(low, high);
    let request = BoundingBoxRequest { normal: true, ..Default::default() };
    let bounds = curve.calculate_bounding_box(k, &range, request, false)?.normal.ok_or("Missing composite box")?;
    let lo = bounds.min();
    let hi = bounds.max();
    println!("{key}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", lo.x, lo.y, hi.x, hi.y);
    Ok(())
}
