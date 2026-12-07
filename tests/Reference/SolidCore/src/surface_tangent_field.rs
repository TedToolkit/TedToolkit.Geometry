// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises SolidCore's curve/tangent_field.rs and the matching database writer.

use std::error::Error;

use solidcore::{
    Kernel, Vec3,
    curve::{curve::Curve, tangent_field::{CurveEnd, TangentDirType, TangentField, TangentFieldCurve}},
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface},
    surface::surface::p2::Surface,
    topology::{database_io::{DatabaseReader, DatabaseWriter, FileType}, geometry_write::write_curve},
};

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let flat = patch(false)?;
    let curved = patch(true)?;
    let uv = line(2, Vec3::new(0.1, 0.2, 0.), Vec3::new(0.8, 0.9, 0.))?;
    let first = Vec3::new(0., 1., 0.5);
    let last = Vec3::new(1., 0., -0.5);
    let samples = [-0.1, 0., 1e-10, 0.25, 0.5, 0.8, 1. - 2e-8, 1. - 2e-9, 1., 1.1];
    for (key, surface) in [("plane-field", &flat), ("curved-field", &curved)] {
        let field = TangentField::new(&k, &uv, surface, TangentDirType::Interpolate, first, last, None)?;
        emit_field(key, &samples, |t| field.evaluate(&k, t, 1))?;
    }

    let duplicate = patch(false)?;
    let first_field = TangentField::new(&k, &uv, &flat, TangentDirType::Interpolate, first, last, None)?;
    let same = TangentField::new(&k, &uv, &duplicate, TangentDirType::Interpolate, first, last, None)?;
    let constant = TangentField::new(&k, &uv, &flat, TangentDirType::Constant, first, last, None)?;
    let spatial = line(3, Vec3::ZERO, Vec3::X)?;
    let beginning = line(3, Vec3::ZERO, Vec3::Y)?;
    let finish = line(3, Vec3::X, Vec3::new(1., 2., 0.))?;
    let start = CurveEnd { curve: &beginning, param: 0., opposite: false };
    let end = CurveEnd { curve: &finish, param: 0., opposite: true };
    let from_curves = TangentField::create(&k, 1e-6, &spatial, &uv, &flat, start, end)?;
    emit_field("adjacent", &[0., 0.5, 1.], |t| from_curves.evaluate(&k, t, 1))?;
    print_row("flags", [
        flag(first_field.approx_eq(&k, &same)?),
        flag(first_field.approx_eq(&k, &constant)?),
        flag(first_field.evaluate(&k, 0.5, 2).is_err()),
        flag(TangentField::create(&k, 1e-6, &spatial, &uv, &flat, start, CurveEnd { param: 1., ..end }).is_err()),
    ]);

    let archived = Curve::from(TangentFieldCurve::new(&k, uv, Surface::from(curved), TangentDirType::Perpendicular,
        first, last, None)?);
    for (key, encoding, version) in [("ascii", FileType::Ascii, 30), ("le", FileType::Binary, 36), ("be", FileType::ByteSwap, 36)] {
        let mut writer = DatabaseWriter::open_for_write(encoding).with_round_trip_doubles(true);
        writer.write_type(archived.type_code(), Some(archived.dim()));
        write_curve(&archived, &mut writer, version)?;
        let bytes = writer.into_bytes();
        print_row(&format!("data-{key}"), bytes.iter().map(|&byte| f64::from(byte)));
        let mut reader = DatabaseReader::new();
        reader.open_for_read(bytes, encoding);
        let header = reader.read_type(true)?;
        let curve = Curve::read_from_db(&k, header.type_code.unwrap(), &mut reader, header.dim.unwrap(), version)?;
        let mut row = vec![f64::from(encoding.code()), version as f64, reader.in_stream().unwrap().position() as f64,
            flag(archived.approx_eq(&k, &curve)?)];
        for t in [0., 0.31, 0.68, 1.] {
            row.push(t);
            for v in curve.evaluate(&k, t, 1, true, false)? {
                row.extend([v.x, v.y, v.z]);
            }
        }
        print_row(key, row);
    }
    Ok(())
}

fn line(dim: u64, a: Vec3, b: Vec3) -> solidcore::Result<Curve> {
    Ok(Curve::from(BSplineCurve::create_line_segment(dim, a, b)?))
}

fn patch(curved: bool) -> solidcore::Result<BSplineSurface> {
    BSplineSurface::create_bilinear_surface(Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::new(1., 1., flag(curved)))
}

fn emit_field(name: &str, sites: &[f64], evaluate: impl Fn(f64) -> solidcore::Result<Vec<Vec3>>) -> solidcore::Result<()> {
    let mut row = Vec::new();
    for &t in sites {
        row.push(t);
        for v in evaluate(t)? {
            row.extend([v.x, v.y, v.z]);
        }
    }
    print_row(name, row);
    Ok(())
}

fn flag(value: bool) -> f64 {
    f64::from(u8::from(value))
}

fn print_row(name: &str, row: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in row {
        print!("\t{value:.17e}");
    }
    println!();
}
