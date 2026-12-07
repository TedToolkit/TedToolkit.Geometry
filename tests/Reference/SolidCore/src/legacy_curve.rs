// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Emits the exact curve records replayed by the managed legacy reader.

use solidcore::{
    Kernel, Vec3,
    curve::{
        curve::{Curve, CurveKind, p2::{BSPLINE_CURVE_TYPE, COMPOSITE_CURVE_TYPE, HERMITE_CURVE_TYPE, PROJECTED_CURVE_TYPE}},
        hermite_curve::HermiteCurve,
        line::{BoundedLineOptions, Line},
        offset_curve::OffsetCurve,
    },
    geom::{axis2_placement::Axis2Placement, extent1d::Extent1d},
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as Nurb, math::{CPoint, NOW}},
    topology::{database_io::{DatabaseReader, DatabaseWriter, FileType}, geometry_write::write_curve},
};
use std::{error::Error, io::Read};

pub fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let v = Vec3::new;
    let mut line = Line::bounded(v(0.25, -0.5, 1.5), v(2., 1., 1.), &Extent1d::from_min_max(0.2, 1.2),
        &BoundedLineOptions { scale: 3., inside_out: true, ..Default::default() });
    line.edit_parameterization(&Extent1d::from_min_max(-2., 4.))?;
    let line = Curve::from(line);
    let plane = v(2., -1., 0.5);
    let eye = v(0.5, -0.4, 9.);

    for (name, format, version, projection_type, axis, auxiliary, derivatives) in [
        ("parallel-v32-ascii", FileType::Ascii, 32, 0, v(0., 0., 2.), Vec3::ZERO, true),
        ("perspective-v34-le", FileType::Binary, 34, 1, Vec3::Z, Vec3::ZERO, false),
        ("perspective-v36-ascii", FileType::Ascii, 36, 1, v(0., 0.6, 0.8), eye, false),
        ("rotation-v36-be", FileType::ByteSwap, 36, 2, v(0., 0., 2.), v(1., 0.5, 1.), true),
    ] {
        let mut writer = begin(format);
        projection(&mut writer, version, plane, axis, auxiliary, projection_type);
        curve(&mut writer, &line, version)?;
        capture(&kernel, name, writer, version, derivatives)?;
    }

    let mut nested = begin(FileType::Ascii);
    projection(&mut nested, 36, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, 99);
    projection(&mut nested, 36, plane, Vec3::Z, Vec3::ZERO, 0);
    curve(&mut nested, &line, 36)?;
    capture(&kernel, "nested-unknown", nested, 36, true)?;

    let poly = spline(vec![CPoint::new(0., 2., 2., NOW), CPoint::new(1., 3., 2., NOW), CPoint::new(2., 1., 2., NOW)])?;
    let rational = spline(vec![CPoint::new(1., 0., 0., 1.), CPoint::new(1.5, 1.5, 0., 0.75), CPoint::new(3., 0., 0., 1.)])?;
    let signed = spline(vec![CPoint::new(-1., -2., -3., -1.), CPoint::new(-0.5, 0., 0., 0.), CPoint::new(-2., -1., -4., -1.)])?;
    for (name, format, version, header_dimension, spline) in [
        ("spline-poly-v32-ascii", FileType::Ascii, 32, 3, &poly),
        ("spline-rational-v36-le", FileType::Binary, 36, 3, &rational),
        ("spline-signed-v36-be", FileType::ByteSwap, 36, 3, &signed),
        ("spline-3d-as-2d", FileType::Binary, 36, 2, &poly),
    ] {
        let mut writer = begin(format);
        writer.write_type(BSPLINE_CURVE_TYPE, Some(header_dimension));
        spline.write_to_db(&mut writer, version)?;
        // The stored zero weight is evaluable, but the pinned derivative evaluator returns NaNs.
        capture(&kernel, name, writer, version, name != "spline-signed-v36-be")?;
    }

    let mut hermite = begin(FileType::Ascii);
    hermite.write_type(HERMITE_CURVE_TYPE, Some(3));
    for row in [[1., 0., 1.], [2., 0., 0.], [100., 200., 300.], [10., 20., 30.], [0., 1., 0.], [0., 0., -1.]] {
        hermite.reals(&row);
    }
    capture(&kernel, "hermite-stored-basis", hermite, 36, true)?;

    let mut offset = OffsetCurve::new(3, Curve::from(poly), Extent1d::from_min_max(2.25, 4.5), Vec3::Z, 0.125, true)?;
    let _ = offset.reverse_parameterization(&Extent1d::from_min_max(2.25, 4.5));
    let mut writer = begin(FileType::ByteSwap);
    projection(&mut writer, 36, plane, Vec3::Z, Vec3::ZERO, 0);
    curve(&mut writer, &Curve::from(offset), 36)?;
    capture(&kernel, "projected-offset-be", writer, 36, true)?;

    let hermite = Curve::from(HermiteCurve::new(Vec3::ZERO, Vec3::X, Vec3::new(1., 1., 0.), Vec3::X, 3));
    let mut composite = begin(FileType::Ascii);
    composite.write_type(COMPOSITE_CURVE_TYPE, Some(3));
    field(&mut composite, 2);
    flag(&mut composite, 1);
    for (segment, sense, incoming, outgoing) in [(&line, 1, 0.5, 0.25), (&hermite, 0, 0.25, 0.5)] {
        field(&mut composite, 2);
        flag(&mut composite, sense);
        composite.reals(&[incoming]);
        composite.reals(&[outgoing]);
        flag(&mut composite, 1);
        composite.out_str(" SmCompositeCurve->CurveBeingConverted\n");
        curve(&mut composite, segment, 36)?;
    }
    capture(&kernel, "composite-ascii", composite, 36, true)?;

    for (name, depth) in [("nested-limit", 31), ("nested-excessive", 32)] {
        let mut writer = begin(FileType::Binary);
        for _ in 0..depth {
            projection(&mut writer, 36, plane, Vec3::Z, Vec3::ZERO, 0);
        }
        curve(&mut writer, &line, 36)?;
        capture(&kernel, name, writer, 36, true)?;
    }
    let mut truncated = begin(FileType::Binary);
    truncated.write_type(PROJECTED_CURVE_TYPE, Some(3));
    truncated.write_doubles(&[0., 0.]);
    capture(&kernel, "truncated", truncated, 36, false)?;
    let mut oversized = begin(FileType::ByteSwap);
    oversized.write_type(BSPLINE_CURVE_TYPE, Some(3));
    oversized.write_long(i64::MAX / 256);
    oversized.write_short(2);
    oversized.write_short(0);
    oversized.write_short(3);
    oversized.write_longs(&[1, 6]);
    capture(&kernel, "oversized", oversized, 36, false)?;
    let mut unknown = begin(FileType::Ascii);
    unknown.write_type(14099, Some(3));
    capture(&kernel, "unsupported", unknown, 36, false)?;
    Ok(())
}

/// Reads bytes generated by the managed writer and evaluates the resulting native curve.
pub fn probe() -> Result<(), Box<dyn Error>> {
    let mut arguments = std::env::args().skip(2);
    let version = arguments.next().ok_or("missing version")?.parse::<u64>()?;
    let encoding = FileType::from_code(arguments.next().ok_or("missing encoding")?.parse::<i32>()?)?;
    let compare_derivatives = arguments.next().ok_or("missing derivative flag")? == "1";
    let mut bytes = Vec::new();
    std::io::stdin().read_to_end(&mut bytes)?;
    let mut reader = DatabaseReader::new();
    reader.open_for_read(bytes, encoding);
    reader.set_version(version);
    let header = reader.read_type(true)?;
    let kernel = Kernel::default();
    let curve = Curve::read_from_db(&kernel, header.type_code.ok_or("missing type")?, &mut reader,
        header.dim.ok_or("missing dimension")?, version)?;
    let domain = curve.natural_interval();
    print!("{}\t{:.17e}\t{:.17e}", reader.in_stream().unwrap().position(), domain.min(), domain.max());
    for parameter in arguments {
        for sample in evaluate(&kernel, &curve, parameter.parse()?, compare_derivatives)? {
            vector(sample);
        }
    }
    println!();
    Ok(())
}

fn spline(controls: Vec<CPoint>) -> Result<BSplineCurve, Box<dyn Error>> {
    Ok(BSplineCurve::from_nurb(Nurb::new(controls, 2, vec![2., 2., 2., 5., 5., 5.])?, 3, false))
}

fn begin(file_type: FileType) -> DatabaseWriter {
    DatabaseWriter::open_for_write(file_type).with_round_trip_doubles(true)
}

fn curve(writer: &mut DatabaseWriter, curve: &Curve, version: u64) -> Result<(), Box<dyn Error>> {
    writer.write_type(curve.type_code(), Some(curve.dim()));
    write_curve(curve, writer, version)?;
    Ok(())
}

fn field(writer: &mut DatabaseWriter, value: u64) {
    if writer.file_type() == FileType::Ascii {
        writer.out_u64(value).out_str("\n");
    } else {
        writer.write_longs(&[value]);
    }
}

fn flag(writer: &mut DatabaseWriter, value: i32) {
    if writer.file_type() == FileType::Ascii {
        writer.out_i64(i64::from(value)).out_str("\n");
    } else {
        writer.write_boolean(value);
    }
}

fn projection(writer: &mut DatabaseWriter, version: u64, point: Vec3, axis: Vec3, auxiliary: Vec3, kind: u64) {
    writer.write_type(PROJECTED_CURVE_TYPE, Some(3));
    writer.reals(&[point.x, point.y, point.z]);
    writer.reals(&[axis.x, axis.y, axis.z]);
    if version > 34 {
        writer.reals(&[auxiliary.x, auxiliary.y, auxiliary.z]);
    }
    field(writer, kind);
    if writer.file_type() == FileType::Ascii {
        writer.out_str(" ProjectedCurve->ProjectedCurve\n");
    }
}

fn capture(kernel: &Kernel, name: &str, writer: DatabaseWriter, version: u64, derivatives: bool)
    -> Result<(), Box<dyn Error>>
{
    let file_type = writer.file_type();
    let bytes = writer.into_bytes();
    print!("data-{name}");
    for byte in &bytes {
        print!("\t{byte}");
    }
    println!();
    let mut db = DatabaseReader::new();
    db.open_for_read(bytes, file_type);
    db.set_version(version);
    let header = db.read_type(true)?;
    let result = Curve::read_from_db(kernel, header.type_code.unwrap(), &mut db, header.dim.unwrap(), version);
    print!("{name}\t{}\t{version}\t{}", file_type.code(), u8::from(result.is_ok()));
    if let Ok(mut curve) = result {
        let domain = curve.natural_interval();
        print!("\t{}\t{:.17e}\t{:.17e}\t{}", db.in_stream().unwrap().position(), domain.min(), domain.max(), u8::from(derivatives));
        for u in [0., 0.23, 0.89, 1.] {
            let t = domain.evaluate(u);
            print!("\t{t:.17e}");
            for sample in evaluate(kernel, &curve, t, derivatives)? {
                vector(sample);
            }
        }
        if name == "rotation-v36-be" {
            println!();
            let mut placement = Axis2Placement::IDENTITY;
            placement.rotate_about_axis(std::f64::consts::FRAC_PI_2, Vec3::Z);
            placement.set_origin(Vec3::new(2., -1., 1.));
            curve.transform(kernel, &placement, None)?;
            print!("placed-rotation");
            let t = domain.evaluate(0.41);
            print!("\t{t:.17e}");
            vector(curve.evaluate_point(kernel, t)?);
        }
    }
    println!();
    Ok(())
}

fn evaluate(kernel: &Kernel, curve: &Curve, t: f64, derivatives: bool) -> Result<Vec<Vec3>, Box<dyn Error>> {
    if let CurveKind::Composite(composite) = curve.kind() {
        // Native composite evaluation is exposed through its ordered segment curves.
        let segments = composite.segments();
        let mut start = composite.natural_interval().min();
        for (index, segment) in segments.iter().enumerate() {
            let range = segment.curve.natural_interval();
            let end = start + range.length();
            if t < end || index + 1 == segments.len() {
                let local = if segment.same_sense { range.min() + (t - start) } else { range.max() - (t - start) };
                let mut samples = evaluate(kernel, &segment.curve, local, derivatives)?;
                if derivatives && !segment.same_sense {
                    samples[1] = -samples[1];
                }
                return Ok(samples);
            }
            start = end;
        }
        return Err("empty composite fixture".into());
    }
    let mut samples = vec![curve.evaluate_point(kernel, t)?];
    if derivatives {
        samples.extend(curve.evaluate(kernel, t, 2, false, false)?.into_iter().skip(1));
    }
    Ok(samples)
}

fn vector(v: Vec3) {
    print!("\t{:.17e}\t{:.17e}\t{:.17e}", v.x, v.y, v.z);
}
