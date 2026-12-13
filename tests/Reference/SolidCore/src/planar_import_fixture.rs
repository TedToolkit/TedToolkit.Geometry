use super::{
    EllipseSupport, chord_coordinates, collapsed_coordinate, ellipse_support, scale_point,
    scale_value, transform_anchor,
};
use solidcore_ops::Error;
use solidcore_record::Vec2;

pub(super) fn run(mut report_chord_refusal: impl FnMut(usize, &Error)) {
    print!("chords");
    for (index, (point, leading, trailing)) in [
        (Vec2::new(0.875, 0.15625), 0.25, 1.5),
        (Vec2::new(0.25, 0.), 0.25, 1.5),
        (Vec2::new(1.5, 0.), 0.25, 1.5),
        (Vec2::new(0.5, -0.125), 0., 1.),
        (Vec2::ZERO, 0., 0.),
        (Vec2::ZERO, 1., 0.),
        (Vec2::ZERO, -f64::MAX, f64::MAX),
        (Vec2::new(0., f64::MAX), 0., 0.5),
        (Vec2::new(f64::NAN, 0.), 0., 1.),
    ].into_iter().enumerate() {
        let coordinates = chord_coordinates(point, leading, trailing);
        if let Err(error) = &coordinates {
            report_chord_refusal(index, error);
        }
        let success = u8::from(coordinates.is_ok());
        let Vec2 { x, y } = coordinates.unwrap_or(Vec2::ZERO);
        print!("\t{success}\t{x:.17e}\t{y:.17e}");
    }
    println!();
    print!("ellipse");
    for (center, major, ratio) in [
        (Vec2::new(2., 1.), Vec2::new(3., 4.), 0.5),
        (Vec2::ZERO, Vec2::new(3e200, 4e200), 0.75),
        (Vec2::ZERO, Vec2::ZERO, 0.5),
        (Vec2::new(f64::INFINITY, 1.), Vec2::new(3., 4.), 0.5),
        (Vec2::ZERO, Vec2::new(3., 4.), 1.5),
        (Vec2::ZERO, Vec2::new(f64::from_bits(1), 0.), 0.25),
        (Vec2::ZERO, Vec2::new(f64::from_bits(1), 0.), 1.),
    ] {
        let status = match ellipse_support(center, major, ratio) {
            EllipseSupport::Valid => 0, EllipseSupport::InvalidMajor => 1, EllipseSupport::CollapsedMinor => 2,
        };
        print!("\t{status}");
    }
    println!();
    let scaled = scale_point(Vec2::new(2.5, -0.125), 25.4);
    let tiny = Vec2::new(f64::from_bits(1), -f64::from_bits(1));
    let underflow = scale_point(tiny, 0.25);
    println!("scaling\t{:.17e}\t{:.17e}\t{:.17e}\t{}\t{}\t{}",
        scaled.x, scaled.y, scale_value(2.5, 25.4),
        u8::from(collapsed_coordinate(tiny, underflow)), u8::from(underflow.y.is_sign_negative()),
        u8::from(scale_value(f64::MAX, 2.).is_infinite()));
    let anchor = transform_anchor(Vec2::new(1.0000000000000002, 1e16), 1.0000000000000002, Vec2::new(-1.0000000000000004, -1e16));
    println!("anchor\t{:.17e}\t{:.17e}", anchor.x, anchor.y);
}
