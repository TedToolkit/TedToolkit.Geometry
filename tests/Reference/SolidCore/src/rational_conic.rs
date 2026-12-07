// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the analytic conic cases in SolidCore's curve/conic.rs.

use std::error::Error;

use solidcore::{
    Kernel,
    curve::{conic::{Conic, ConicType}, curve::Curve},
    geom::{extent1d::Extent1d, vector2d::Vec2},
    topology::database_io::{DatabaseReader, DatabaseWriter, FileType},
};

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut ellipse = Conic::new(ConicType::Ellipse, 2., 1.);
    ellipse.transform_2d(std::f64::consts::FRAC_PI_6, Vec2::new(-0.3, -0.4));
    let mut hyperbola = Conic::new(ConicType::Hyperbola, 1.5, 0.7);
    hyperbola.transform_2d(0.4, Vec2::new(0.3, -0.2));
    let parabola = Conic::new(ConicType::Parabola, 1., 0.);
    let line = Conic::new(ConicType::Line, 0.5, 0.);
    jet("ellipse", &ellipse, &[-1., -0.7, 0.2, 0.9, 1., 1.5, 2.5, 3., 4.], false)?;
    jet("hyperbola", &hyperbola, &[-2.3, -0.5, 0., 0.3, 0.8, 1.2], false)?;
    jet("parabola", &parabola, &[-3., 0., 2.], false)?;
    jet("line", &line, &[-1., 0., 3.], false)?;
    jet("flat-ellipse", &Conic::new(ConicType::Ellipse, 2., 0.), &[0., 2.], true)?;
    jet("flat-hyperbola", &Conic::new(ConicType::Hyperbola, 2., 0.), &[0., 1e-15], true)?;
    jet("vertical-ellipse", &Conic::new(ConicType::Ellipse, 0., 3.), &[-1., 1., 3.], true)?;
    print_row("hyperbola-implicit", hyperbola.compute_implicit_equation());
    for (name, conic, sites) in [
        ("ellipse-invert", &ellipse, &[-0.7, 0.2, 0.9, 1.5, 2.5][..]),
        ("hyperbola-invert", &hyperbola, &[-0.7, -0.01, 0.2, 0.8][..]),
    ] {
        let mut row = Vec::new();
        for &site in sites {
            let point = conic.evaluate_point(site);
            row.extend([point.x, point.y, conic.invert_point_on_conic(point).ok_or("cannot invert conic point")?]);
        }
        print_row(name, row);
    }
    let (knots, mults) = ellipse.knots(Some(&Extent1d::from_min_max(0., 5.)));
    print_row("ellipse-knots", knots.into_iter().zip(mults).flat_map(|(t, m)| [t, m as f64]));

    let a = Conic::new(ConicType::Ellipse, 2., 1.);
    let b = Conic::new(ConicType::Ellipse, 1., 2.);
    intersections("ellipse-pair", &a, &b)?;
    let mut a_placed = a;
    let mut b_placed = b;
    a_placed.transform_2d(0.4, Vec2::new(0.5, -0.7));
    b_placed.transform_2d(-0.36, Vec2::new(0.7, -0.2));
    intersections("placed-pair", &a_placed, &b_placed)?;
    intersections("hyperbola-line", &Conic::new(ConicType::Hyperbola, 2., 1.), &line)?;
    let crossing_line = Conic::new(ConicType::Line, 4., 0.);
    intersections("line-parabola", &crossing_line, &parabola)?;
    print_row("parabola-native-polynomial", parabola.intersect_implicit_conic(&crossing_line.compute_implicit_equation())?);

    archive("conic-ascii", FileType::Ascii, ConicType::Hyperbola, 2.5, 0.5, [1., 2., 0.25])?;
    archive("conic-le", FileType::Binary, ConicType::Line, 0.5, 0., [-0.7, 0.3, -0.45])?;
    archive("conic-be", FileType::ByteSwap, ConicType::Ellipse, 2.5, 1.3, [0.2, -1.4, 0.8])?;
    Ok(())
}

fn jet(name: &str, curve: &Conic, sites: &[f64], repair: bool) -> Result<(), Box<dyn Error>> {
    let mut values = Vec::new();
    for &t in sites {
        values.push(t);
        for v in curve.evaluate(t, 2, repair)? {
            values.extend([v.x, v.y]);
        }
    }
    print_row(name, values);
    Ok(())
}

fn intersections(name: &str, first: &Conic, second: &Conic) -> Result<(), Box<dyn Error>> {
    let intersections = first.intersect_conic(second, 1e-5)?;
    if intersections.is_empty() {
        return Err(format!("missing native {name} intersections").into());
    }
    print_row(name, intersections.into_iter().flat_map(|hit| {
        let p = first.evaluate_point(hit.param);
        [hit.param, hit.other_param, hit.distance, p.x, p.y]
    }));
    Ok(())
}

fn archive(name: &str, file_type: FileType, kind: ConicType, a: f64, b: f64, placement: [f64; 3])
    -> Result<(), Box<dyn Error>>
{
    let mut writer = DatabaseWriter::open_for_write(file_type).with_round_trip_doubles(true);
    writer.write_type(Conic::TYPE, Some(2));
    if file_type == FileType::Ascii {
        writer.out_i64(kind.code()).out_str(" SmConic conic type\n");
    } else {
        writer.write_long(kind.code());
    }
    writer.reals(&[a]);
    writer.reals(&[b]);
    writer.reals(&placement[..2]);
    writer.reals(&placement[2..]);
    let bytes = writer.into_bytes();
    print_row(&format!("data-{name}"), bytes.iter().map(|&value| f64::from(value)));
    let mut reader = DatabaseReader::new();
    reader.open_for_read(bytes, file_type);
    let header = reader.read_type(true)?;
    let kernel = Kernel::default();
    let curve = Curve::read_from_db(&kernel, header.type_code.unwrap(), &mut reader, header.dim.unwrap(), 36)?;
    let domain = curve.natural_interval();
    let mut row = vec![f64::from(file_type.code()), reader.in_stream().unwrap().position() as f64,
        domain.min(), domain.max()];
    for t in [-0.33, 0., 0.71] {
        row.push(t);
        for v in curve.evaluate(&kernel, t, 2, false, false)? {
            row.extend([v.x, v.y, v.z]);
        }
    }
    print_row(name, row);
    Ok(())
}

fn print_row(name: &str, row: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in row {
        print!("\t{value:.17e}");
    }
    println!();
}
