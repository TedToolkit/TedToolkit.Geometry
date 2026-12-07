use solidcore::{
    Kernel, Vec3,
    curve::{
        curve::{Curve, CurveKind, p2::PARABOLA_TYPE},
        ellipse::{Ellipse, EllipseOptions},
        hyperbola::Hyperbola,
        parabola::Parabola,
    },
    geom::extent1d::Extent1d,
    topology::{
        database_io::{DatabaseReader, DatabaseWriter, FileType},
        geometry_write::write_curve,
    },
};
use std::{error::Error, io::Read};

pub fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let center = Vec3::new(1., -2., 3.);
    let circle = Curve::from(Ellipse::new_circle(&kernel, center, Vec3::Y, Vec3::Z,
        Extent1d::from_min_max(0., 360.), 2.5, &EllipseOptions::default())?);
    let ellipse = Curve::from(Ellipse::new(&kernel, center, Vec3::X, Vec3::Y,
        Extent1d::from_min_max(-30., 230.), 4., 1.25,
        &EllipseOptions { inside_out: true, ..EllipseOptions::default() })?);
    let tilted = Curve::from(Ellipse::new(&kernel, center, Vec3::new(1., 0., 1.), Vec3::new(-1., 2., 1.),
        Extent1d::from_min_max(0., 360.), 3., 1.25, &EllipseOptions::default())?);
    let planar = Curve::from(Ellipse::new(&kernel, Vec3::new(1., -2., 0.), Vec3::X, Vec3::Y,
        Extent1d::from_min_max(55., 210.), 3., 1.25,
        &EllipseOptions { dim: 2, ..EllipseOptions::default() })?);
    let hyperbola = Curve::from(Hyperbola::new(center, Vec3::Y, Vec3::Z,
        Extent1d::from_min_max(-0.7, 1.2), 2.25, 1.125, 3));
    for (name, curve, dimension, encoding, version) in [
        ("circle-ascii-v36", circle, 3, FileType::Ascii, 36),
        ("ellipse-reversed-le-v36", ellipse, 3, FileType::Binary, 36),
        ("ellipse-projected-be-v36", tilted, 2, FileType::ByteSwap, 36),
        ("ellipse-planar-ascii-v36", planar, 2, FileType::Ascii, 36),
        ("hyperbola-be-v36", hyperbola, 3, FileType::ByteSwap, 36),
    ] {
        let mut writer = begin(encoding);
        writer.write_type(curve.type_code(), Some(dimension));
        write_curve(&curve, &mut writer, version)?;
        capture(&kernel, name, writer, version)?;
    }
    let limits = Extent1d::from_min_max(-1.5, 2.5);
    let parabola = Parabola::new(center, Vec3::X, Vec3::Z, limits, 0.625, 3);
    let mut writer = begin(FileType::Ascii);
    writer.write_type(PARABOLA_TYPE, Some(3));
    for v in [center, Vec3::X, Vec3::Z] {
        writer.reals(&[v.x, v.y, v.z]);
    }
    writer.reals(&[limits.min(), limits.max()]);
    writer.reals(&[0.625]);
    parabola.base().write_to_db(&mut writer, 32)?;
    capture(&kernel, "parabola-ascii-v32", writer, 32)?;
    Ok(())
}

pub fn probe() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(2);
    let version = args.next().ok_or("missing version")?.parse::<u64>()?;
    let format = FileType::from_code(args.next().ok_or("missing encoding")?.parse::<i32>()?)?;
    let _jets = args.next().ok_or("missing derivative flag")?;
    let parameters = args.map(|arg| arg.parse::<f64>()).collect::<Result<Vec<_>, _>>()?;
    if parameters.len() % 2 != 0 {
        return Err("conic probe requires spline and STEP parameter pairs".into());
    }
    let mut bytes = Vec::new();
    std::io::stdin().read_to_end(&mut bytes)?;
    let kernel = Kernel::default();
    let (curve, read) = read(&kernel, bytes, format, version)?;
    header(&curve, read)?;
    for pair in parameters.chunks_exact(2) {
        sample(&kernel, &curve, pair[0], pair[1])?;
    }
    println!();
    Ok(())
}

fn begin(format: FileType) -> DatabaseWriter {
    DatabaseWriter::open_for_write(format).with_round_trip_doubles(true)
}

fn read(kernel: &Kernel, bytes: Vec<u8>, format: FileType, version: u64) -> Result<(Curve, usize), Box<dyn Error>> {
    let mut reader = DatabaseReader::new();
    reader.open_for_read(bytes, format);
    reader.set_version(version);
    let header = reader.read_type(true)?;
    let curve = Curve::read_from_db(kernel, header.type_code.ok_or("missing curve type")?, &mut reader,
        header.dim.ok_or("missing curve dimension")?, version)?;
    Ok((curve, reader.in_stream().ok_or("missing input stream")?.position()))
}

fn capture(kernel: &Kernel, name: &str, writer: DatabaseWriter, version: u64) -> Result<(), Box<dyn Error>> {
    let format = writer.file_type();
    let bytes = writer.into_bytes();
    print!("data-{name}");
    for byte in &bytes {
        print!("\t{byte}");
    }
    println!();
    let (curve, read) = read(kernel, bytes, format, version)?;
    print!("{name}\t{}\t{version}\t", format.code());
    let step = header(&curve, read)?;
    let domain = curve.natural_interval();
    for fraction in [0., 0.173, 0.504, 0.822, 1.] {
        let t = domain.evaluate(fraction);
        let s = step.evaluate(fraction);
        print!("\t{t:.17e}\t{s:.17e}");
        sample(kernel, &curve, t, s)?;
    }
    println!();
    Ok(())
}

fn header(curve: &Curve, read: usize) -> Result<Extent1d, Box<dyn Error>> {
    let (step, reversed, count) = match curve.kind() {
        CurveKind::Ellipse(c) => (c.step_interval(), c.inside_out(), c.polar_converter().natural_knots().len()),
        CurveKind::Hyperbola(c) => (c.step_interval(), false, 0),
        CurveKind::Parabola(c) => (c.step_interval(), false, 0),
        _ => return Err("the record was not a conic".into()),
    };
    let knot = curve.natural_interval();
    print!("{read}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{}\t{}\t{}\t{count}",
        knot.min(), knot.max(), step.min(), step.max(), curve.type_code(), curve.dim(), u8::from(reversed));
    Ok(step)
}

fn sample(kernel: &Kernel, curve: &Curve, t: f64, s: f64) -> Result<(), Box<dyn Error>> {
    vector(curve.evaluate_point(kernel, t)?);
    for &row in curve.evaluate(kernel, t, 2, true, false)?.iter().skip(1) {
        vector(row);
    }
    let values = match curve.kind() {
        CurveKind::Ellipse(c) => c.evaluate_step(s, 2)?,
        CurveKind::Hyperbola(c) => c.evaluate_step(s, 2)?,
        CurveKind::Parabola(c) => c.evaluate_step(s, 2)?,
        _ => return Err("the record was not a conic".into()),
    };
    for row in values {
        vector(row);
    }
    print!("\t{:.17e}\t{:.17e}", curve.convert_t_from_nurbs_to_step(kernel, t)?,
        curve.convert_t_from_step_to_nurbs(kernel, s)?);
    Ok(())
}

fn vector(value: Vec3) {
    print!("\t{:.17e}\t{:.17e}\t{:.17e}", value.x, value.y, value.z);
}
