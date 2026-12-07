use solidcore::curve::curve::Curve;
use solidcore::error::SolidError;
use solidcore::primitive::api_curves::{create_circle, create_line_segment};
use solidcore::sweep::cornered::cornered_sweep;
use solidcore::sweep::stations::{Laws, Path, Piece};
use solidcore::topology::{brep::p1 as body, face, vertex};
use solidcore::{Kernel, Point3, Vec3};
use solidcore_ops::Body;
use std::error::Error;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3};

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    let square = square(Point3::ZERO, Vec3::X, Vec3::Y)?;
    let circle = [Curve::from(create_circle(Point3::ZERO, 2.0)?)];
    for (name, turn, profile, scale) in [
        ("square-right", FRAC_PI_2, square.as_slice(), 1.0),
        ("square-oblique", FRAC_PI_3, square.as_slice(), 1.0),
        ("circle-right", FRAC_PI_2, &circle, 1.0),
        ("scaled-right", FRAC_PI_2, square.as_slice(), 2.0),
    ] {
        let (path, join, normal) = elbow(turn);
        let laws = Laws { end_scale: scale, ..Laws::default() };
        emit(&mut kernel, name, profile, Vec3::Z, &path, &laws, Some((join, normal)))?;
    }

    let (path, join, normal) = bend();
    emit(&mut kernel, "square-bend", &square, Vec3::Z, &path, &Laws::default(), Some((join, normal)))?;
    emit(&mut kernel, "circle-bend", &circle, Vec3::Z, &path, &Laws::default(), Some((join, normal)))?;

    let start = Point3::new(15.0, 0.0, 0.0);
    let closing_corner = Point3::ZERO;
    let closed_points = [
        start, Point3::new(30.0, 0.0, 0.0), Point3::new(30.0, 30.0, 0.0),
        Point3::new(0.0, 30.0, 0.0), closing_corner, start,
    ];
    let closed = polyline(&closed_points);
    let closed_square = self::square(start, Vec3::Y, Vec3::Z)?;
    emit(&mut kernel, "closed-square", &closed_square, Vec3::X, &closed, &Laws::default(), None)?;

    let (elbow, _, _) = elbow(FRAC_PI_2);
    let twist = Laws { twist: 1.0, ..Laws::default() };
    let scale = Laws { end_scale: 2.0, ..Laws::default() };
    refuse(&mut kernel, "refuse-twist", &square, Vec3::Z, &elbow, &twist)?;
    refuse(&mut kernel, "refuse-scaled-arc", &square, Vec3::Z, &path, &scale)?;
    refuse(&mut kernel, "refuse-scaled-closed", &closed_square, Vec3::X, &closed, &scale)?;
    let mut on_corner = closed_points;
    on_corner[0] = closing_corner;
    let closed_on_corner = polyline(&on_corner[..5]);
    let on_corner_section = self::square(closing_corner, Vec3::Y, Vec3::Z)?;
    refuse(&mut kernel, "refuse-corner-at-closure", &on_corner_section, Vec3::X, &closed_on_corner, &Laws::default())?;

    let arc_end = Point3::new(5.0, 0.0, 25.0);
    let adjacent = Path { pieces: vec![path.pieces[0], path.pieces[1],
        Piece::Line { a: arc_end, b: arc_end + Vec3::Y * 10.0 }] };
    refuse(&mut kernel, "refuse-arc-at-corner", &square, Vec3::Z, &adjacent, &Laws::default())?;
    let helix = Path { pieces: vec![Piece::Helix {
        centre: Point3::new(5.0, 0.0, 0.0), axis: Vec3::Z, start: Point3::ZERO, angle: FRAC_PI_2, rise: 1.0,
    }] };
    refuse(&mut kernel, "refuse-helix", &square, Vec3::Z, &helix, &Laws::default())
}

fn square(center: Point3, u: Vec3, v: Vec3) -> solidcore::Result<Vec<Curve>> {
    let points = [center - (u + v) * 1.5, center + (u - v) * 1.5,
        center + (u + v) * 1.5, center + (v - u) * 1.5];
    (0..4).map(|i| create_line_segment(points[i], points[(i + 1) % 4]).map(Curve::from)).collect()
}

fn polyline(points: &[Point3]) -> Path {
    Path { pieces: points.windows(2).map(|w| Piece::Line { a: w[0], b: w[1] }).collect() }
}

fn elbow(turn: f64) -> (Path, Point3, Vec3) {
    let join = Vec3::Z * 20.0;
    let out = Vec3::new(turn.sin(), 0.0, turn.cos());
    (polyline(&[Point3::ZERO, join, join + out * 15.0]), join, Vec3::Z + out)
}

fn bend() -> (Path, Point3, Vec3) {
    let first = Vec3::Z * 20.0;
    let next = Point3::new(5.0, 0.0, 25.0);
    let join = next + Vec3::X * 15.0;
    (Path { pieces: vec![
        Piece::Line { a: Point3::ZERO, b: first },
        Piece::Arc { centre: first + Vec3::X * 5.0, axis: Vec3::Y, start: first, angle: FRAC_PI_2 },
        Piece::Line { a: next, b: join },
        Piece::Line { a: join, b: join + Vec3::Y * 12.0 },
    ] }, join, Vec3::X + Vec3::Y)
}

fn emit(kernel: &mut Kernel, key: &str, profile: &[Curve], normal: Vec3, path: &Path, laws: &Laws<'_>,
    plane: Option<(Point3, Vec3)>) -> Result<(), Box<dyn Error>> {
    let swept = cornered_sweep(kernel, profile, normal, path, laws)?;
    let faces = body::faces(&swept, None)?;
    let vertices = body::vertices(&swept, None)?;
    let mut points = Vec::new();
    if let Some((origin, normal)) = plane {
        for id in &vertices {
            let point = vertex::point(&swept, *id)?;
            if ((point - origin).dot(normal)).abs() <= 1e-8 {
                points.push(point);
            }
        }
    }
    let mut circular_supports = 0;
    let mut revolutions = 0;
    for id in &faces {
        if let Some(surface) = face::p2::surface(&swept, *id)? {
            let kind = format!("{:?}", surface.kind());
            circular_supports += usize::from(kind.starts_with("Cone("));
            revolutions += usize::from(kind.starts_with("SurfOfRevolution("));
        }
    }
    let edge_count = body::edges(&swept, None)?.len();
    let volume = Body::from_kernel(swept).volume(1e-10)?;
    print!("{key}\t{volume:.17}\t{}\t{edge_count}\t{}\t{circular_supports}\t{revolutions}\t{}",
        faces.len(), vertices.len(), points.len());
    for p in points {
        print!("\t{:.17}\t{:.17}\t{:.17}", p.x, p.y, p.z);
    }
    println!();
    Ok(())
}

fn refuse(kernel: &mut Kernel, key: &str, profile: &[Curve], normal: Vec3, path: &Path, laws: &Laws<'_>)
    -> Result<(), Box<dyn Error>> {
    let result = cornered_sweep(kernel, profile, normal, path, laws);
    if !matches!(result, Err(SolidError::Unsupported { .. })) {
        return Err(format!("{key} did not report unsupported geometry").into());
    }
    println!("{key}\t0");
    Ok(())
}
