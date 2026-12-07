// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{
    Kernel, Vec3,
    curve::{
        crv_on_surf::CrvOnSurf,
        curve::{Curve, p2::ISO_CURVE_TYPE},
        line::Line,
        ellipse::{Ellipse, EllipseOptions, p2::PolarConversion},
    },
    geom::{extent1d::Extent1d, extent2d::Extent2d, vector2d::Vec2},
    nurbs::{
        b_spline_curve::BSplineCurve,
        b_spline_surface::BSplineSurface, b_spline_surface_n_lib::p2::EvaluateFlags,
        crv_basic, srf_basic, math::{CPoint, NOW, NOZ},
    },
    surface::{
        cone::Cone,
        curve_bounded_surface::CurveBoundedSurface,
        offset_surface::OffsetSurface,
        plane::Plane,
        sphere::{Sphere, SphereOptions},
        surf_of_extrusion::SurfOfExtrusion,
        surf_of_revolution::SurfOfRevolution,
        torus::{Torus, TorusOptions},
        surface::{
            Surface, p1::StepSurface,
            p2::{B_SPLINE_SURFACE_TYPE, CURVE_BOUNDED_SURFACE_TYPE, OFFSET_SURFACE_TYPE, PLANE_TYPE, STEP_SURFACE_TYPE},
        },
    },
    topology::{
        database_io::{DatabaseReader, DatabaseWriter, FileType},
        geometry_write::{write_curve, write_surface},
    },
};
use std::{error::Error, io::Read};

pub fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let regular = [
        (2., -3.), (2.75, -1.75), (4., 0.5), (5., 1.),
    ];
    let extended = [
        (0., -4.), (2., -3.), (2.75, -1.75), (4., 0.5), (5., 1.), (7., 2.),
    ];
    for (name, format, version, kind, unclamped, jets) in [
        ("polynomial-ascii-v32", FileType::Ascii, 32, 0, false, true),
        ("positive-rational-le-v36", FileType::Binary, 36, 1, false, true),
        ("unclamped-rational-be-v36", FileType::ByteSwap, 36, 1, true, true),
        ("signed-zero-be-v36", FileType::ByteSwap, 36, 2, false, false),
    ] {
        let surface = Surface::from(spline(kind, unclamped)?);
        let mut writer = begin(format);
        typed_surface(&mut writer, &surface, version)?;
        let samples = if unclamped { &extended[..] } else { &regular[..] };
        capture_surface(&kernel, name, writer, version, samples, jets)?;
    }
    let bounds = Extent2d::from_bounds(2., -3., 5., 1.);
    let plane = Surface::from(Plane::new(Vec3::new(1., 2., 3.), Vec3::Y, Vec3::Z, Vec2::new(2., 0.5), &bounds));
    let mut plane_record = begin(FileType::Ascii);
    typed_surface(&mut plane_record, &plane, 36)?;
    capture_surface(&kernel, "plane-ascii-v36", plane_record, 36, &regular, true)?;

    let mut cached_plane = begin(FileType::ByteSwap);
    write_cached_plane(&mut cached_plane)?;
    capture_surface(&kernel, "plane-cached-domain-be", cached_plane, 36, &regular, true)?;

    let support = Surface::from(spline(0, false)?);
    let uv = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(
        vec![CPoint::new(2.25, -2.25, NOZ, NOW), CPoint::new(3., -1.25, NOZ, NOW), CPoint::new(4.5, 0.75, NOZ, NOW)],
        2, vec![2., 2., 2., 5., 5., 5.],
    )?, 2, false));
    let mut trace = CrvOnSurf::new(&kernel, uv, support.clone(),
        Some(Extent2d::from_bounds(2.6, -2., 4., 0.2)), 3)?;
    trace.set_breaks_cache(false, vec![2., 3.25, 5.]);
    let trace = Curve::from(trace);
    let mut writer = begin(FileType::Ascii);
    writer.write_type(trace.type_code(), Some(trace.dim()));
    write_curve(&trace, &mut writer, 36)?;
    capture_curve(&kernel, "curve-on-surface-ascii", writer, 36, &[2., 3.5, 5.])?;

    let mut iso = begin(FileType::ByteSwap);
    iso.write_type(ISO_CURVE_TYPE, Some(3));
    iso.write_longs(&[0]);
    iso.reals(&[3.25]);
    iso.write_boolean(1);
    typed_surface(&mut iso, &support, 36)?;
    capture_curve(&kernel, "iso-surface-be", iso, 36, &[-3., -1.5, 1.])?;

    capture_nested_surfaces(&kernel, &regular)?;
    capture_conic_extrusion(&kernel)?;
    capture_revolution_surfaces(&kernel)?;
    capture_offset_surfaces(&kernel, &regular)?;

    let mut truncated = begin(FileType::Binary);
    truncated.write_type(B_SPLINE_SURFACE_TYPE, None);
    truncated.write_long(2);
    capture_surface(&kernel, "surface-truncated", truncated, 36, &[], false)?;
    let mut oversized = begin(FileType::ByteSwap);
    oversized.write_type(B_SPLINE_SURFACE_TYPE, None);
    oversized.write_long(i64::MAX / 256);
    oversized.write_long(4);
    for field in [2, 1, 0] {
        oversized.write_short(field);
    }
    oversized.write_longs(&[1, 9]);
    capture_surface(&kernel, "surface-oversized", oversized, 36, &[], false)?;
    let mut unknown = begin(FileType::Ascii);
    unknown.write_type(15999, None);
    capture_surface(&kernel, "surface-unsupported", unknown, 36, &[], false)?;
    Ok(())
}

fn write_cached_plane(writer: &mut DatabaseWriter) -> Result<(), Box<dyn Error>> {
    writer.write_type(PLANE_TYPE, None);
    writer.reals(&[1., 2., 3.]);
    writer.reals(&[0., 2., 0.]);
    writer.reals(&[0., 0., 4.]);
    writer.reals(&[2.5, -2.5, 4.5, 0.5]);
    writer.reals(&[2., 0.5]);
    spline(0, false)?.write_to_db(writer, 36)?;
    Ok(())
}

fn capture_conic_extrusion(kernel: &Kernel) -> Result<(), Box<dyn Error>> {
    let angular = Extent1d::from_min_max(20., 165.);
    let ellipse = Ellipse::new(kernel, Vec3::new(1., 2., 3.), Vec3::X, Vec3::Y, angular,
        3., 1.25, &EllipseOptions::default())?;
    let origin = ellipse.evaluate_step_point(angular.min())?;
    let mut surface = SurfOfExtrusion::new(kernel, Curve::from(ellipse), origin, Vec3::new(0.25,-0.5,2.),
        Extent2d::from_bounds(angular.min(), -2., angular.max(), 3.), true)?;
    surface.make_nurb(kernel)?;
    let step = Surface::from(StepSurface::new(Surface::from(surface), true)?);
    let mut writer = begin(FileType::ByteSwap);
    typed_surface(&mut writer, &step, 36)?;
    capture_surface(kernel, "step-elliptic-extrusion-be", writer, 36, &[(5., -3.), (80., 0.5), (160., 2.)], true)?;
    Ok(())
}

fn capture_revolution_surfaces(kernel: &Kernel) -> Result<(), Box<dyn Error>> {
    let origin = Vec3::new(1.0, -2.0, 3.0);
    let x = Vec3::Y;
    let y = Vec3::Z;
    let meridian_center = origin + 4.0 * x;
    let generator = Curve::from(Ellipse::new(kernel, meridian_center, x, Vec3::X,
        Extent1d::from_min_max(-45., 63.), 1.25, 1.75, &EllipseOptions::default())?);
    let mut revolution = SurfOfRevolution::new(kernel, generator.clone(), origin, x, y,
        Extent2d::from_bounds(15., -45., 147., 63.), true)?;
    revolution.make_nurb(kernel)?;
    let version = 36;
    let mut missing_polar = begin(FileType::ByteSwap);
    missing_polar.write_type(SurfOfRevolution::TYPE, None);
    missing_polar.write_boolean(1);
    missing_polar.write_boolean(1);
    missing_polar.write_doubles(&[1., -2., 3., 0., 1., 0., 0., 0., 1., 15., -45., 147., 63.]);
    missing_polar.write_boolean(1);
    missing_polar.write_type(generator.type_code(), Some(generator.dim()));
    write_curve(&generator, &mut missing_polar, version)?;
    PolarConversion::new().write_to_db(&mut missing_polar, version, None, 0)?;
    revolution.base().write_to_db(&mut missing_polar, version)?;
    let name = "revolution-no-polar-be";
    let natural = revolution.base().natural_uv_domain();
    let uv = interior_samples(natural);
    let archived = capture_surface(kernel, name, missing_polar, version, &uv, true)?
        .ok_or("failed to read the revolution without a polar converter")?;
    capture_revolution_charts(kernel, name, &archived, &uv, &[(30., -37.), (80., 0.), (110., 43.)])?;

    let mut cylinder = Cone::new_cylinder_bounded(origin, x, y, 2.5, 11., 286., 6., true, true, false);
    cylinder.make_nurb(kernel)?;
    let mut cone = Cone::new_bounded(origin, x, y, 1.5, 3., 35., 229., 4., false, false, false);
    cone.make_nurb(kernel)?;
    let mut unbounded_cone = Cone::new_unbounded(kernel, origin, x, y, 2., -10., true, true)?;
    unbounded_cone.make_nurb(kernel)?;
    let mut sphere = Sphere::new(kernel, origin, x, y, Extent2d::from_bounds(-37., -65., 199., 73.), 2.75,
        SphereOptions { inside_out: true, ..SphereOptions::default() })?;
    sphere.make_nurb(kernel)?;
    let mut pole_sphere = Sphere::new(kernel, origin, x, y, Extent2d::from_bounds(0., -90., 360., 90.), 2.75,
        SphereOptions { swap_uv: true, ..SphereOptions::default() })?;
    pole_sphere.make_nurb(kernel)?;
    let mut torus = Torus::new(kernel, origin, x, y, Extent2d::from_bounds(35., 26., 292., 287.),
        4.5, 1.25, TorusOptions { swap_uv: true, ..TorusOptions::default() })?;
    torus.make_nurb(kernel)?;

    for (name, step_name, format, version, surface) in [
        ("revolution-swapped-ascii", "step-revolution-swapped-ascii", FileType::Ascii, 36, Surface::from(revolution)),
        ("cylinder-inside-out-le", "step-cylinder-inside-out-le", FileType::Binary, 36, Surface::from(cylinder)),
        ("cone-axial-be", "step-cone-axial-be", FileType::ByteSwap, 36, Surface::from(cone)),
        ("cone-unbounded-be", "step-cone-unbounded-be", FileType::ByteSwap, 36, Surface::from(unbounded_cone)),
        ("sphere-inside-out-be", "step-sphere-inside-out-be", FileType::ByteSwap, 36, Surface::from(sphere)),
        ("sphere-poles-le", "step-sphere-poles-le", FileType::Binary, 36, Surface::from(pole_sphere)),
        ("torus-swapped-le-v32", "step-torus-swapped-le-v32", FileType::Binary, 32, Surface::from(torus)),
    ] {
        let natural = surface.natural_uv_domain_with_nurb(kernel)?;
        let step_domain = surface.step_uv_domain_with_nurb(kernel)?;
        let mut step_samples = interior_samples(step_domain).to_vec();
        let mut uv = interior_samples(natural).to_vec();
        if name == "cone-unbounded-be" {
            step_samples = vec![(25., -8.), (103., 0.), (283., 8.), (95., step_domain.v_max())];
            uv.clear();
        } else if name == "sphere-poles-le" {
            step_samples = vec![(25., -90.), (103., 90.), (283., 0.), (360., -90.)];
            uv.clear();
        } else {
            step_samples.push((step_domain.u_min() - 10., step_domain.v_max() + 1.));
        }
        if uv.is_empty() {
            for &(u, v) in &step_samples {
                let inverse = surface.convert_uv_from_step_to_nurbs(kernel, Vec2::new(u, v))?;
                uv.push((inverse.x, inverse.y));
            }
        }
        let mut writer = begin(format);
        typed_surface(&mut writer, &surface, version)?;
        capture_surface(kernel, name, writer, version, &uv, true)?;

        let step = Surface::from(StepSurface::new(surface.clone(), true)?);
        let mut writer = begin(format);
        typed_surface(&mut writer, &step, version)?;
        capture_surface(kernel, step_name, writer, version, &step_samples, true)?;

        capture_revolution_charts(kernel, name, &surface, &uv, &step_samples)?;
    }
    fn interior_samples(domain: Extent2d) -> [(f64, f64); 3] {
        [(0.21, 0.19), (0.43, 0.63), (0.83, 0.78)].map(|(u, v)|
            (domain.u_interval().evaluate(u), domain.v_interval().evaluate(v)))
    }
    Ok(())
}

fn capture_revolution_charts(kernel: &Kernel, name: &str, surface: &Surface, uv: &[(f64, f64)],
    step_samples: &[(f64, f64)]) -> Result<(), Box<dyn Error>>
{
    print!("map-{name}");
    for &(u, v) in uv {
        let step = surface.convert_uv_from_nurbs_to_step(kernel, Vec2::new(u, v))?;
        let restored = surface.convert_uv_from_step_to_nurbs(kernel, step)?;
        print!("\t{u:.17e}\t{v:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            step.x, step.y, restored.x, restored.y);
    }
    println!();
    print!("jet-{name}");
    for &(u, v) in step_samples {
        print!("\t{u:.17e}\t{v:.17e}");
        let second = surface.evaluate_step(kernel, Vec2::new(u, v), 2, 2, EvaluateFlags::default())?;
        vector(second[2][0]);
        vector(second[1][1]);
        vector(second[0][2]);
    }
    println!();
    Ok(())
}

fn capture_nested_surfaces(kernel: &Kernel, regular: &[(f64, f64)]) -> Result<(), Box<dyn Error>> {
    let profile = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(
        vec![CPoint::new(1., 2., 3., NOW), CPoint::new(2., 4., 3., NOW), CPoint::new(4., 3., 3., NOW)],
        2, vec![2., 2., 2., 5., 5., 5.],
    )?, 3, false));
    let translation = Vec3::new(0.25, -0.75, 2.);
    let domain = Extent2d::from_bounds(2., -3., 5., 1.);
    for (name, format, version, swap) in [
        ("extrusion-ascii-v32", FileType::Ascii, 32, false),
        ("extrusion-swapped-be-v36", FileType::ByteSwap, 36, true),
    ] {
        let mut extrusion = SurfOfExtrusion::new(kernel, profile.clone(), Vec3::new(1., 2., 3.), translation, domain, swap)?;
        extrusion.make_nurb(kernel)?;
        let surface = Surface::from(extrusion);
        let mut writer = begin(format);
        typed_surface(&mut writer, &surface, version)?;
        let swapped: Vec<_> = regular.iter().map(|&(u, v)| (v, u)).collect();
        capture_surface(kernel, name, writer, version, if swap { &swapped } else { regular }, true)?;
        if swap {
            let bounded = Surface::from(CurveBoundedSurface::new(surface.clone(), vec![], vec![], true)?);
            for (wrapped, fixture, kind) in [
                (surface, "step-extrusion-swapped-ascii", FileType::Ascii),
                (bounded, "step-bounded-extrusion-le", FileType::Binary),
            ] {
                let step = Surface::from(StepSurface::new(wrapped, true)?);
                let mut writer = begin(kind);
                typed_surface(&mut writer, &step, 36)?;
                capture_surface(kernel, fixture, writer, 36, &[(1.25, -4.), (3.2, -1.), (5., 1.5)], true)?;
            }
        }
    }
    let mut step_plane = begin(FileType::ByteSwap);
    step_plane.write_type(STEP_SURFACE_TYPE, None);
    write_cached_plane(&mut step_plane)?;
    capture_surface(kernel, "step-plane-cached-be", step_plane, 36, regular, true)?;

    let basis = Surface::from(spline(0, false)?);
    let spatial = Curve::from(BSplineCurve::create_line_segment(3, Vec3::new(1.,2.,3.), Vec3::new(3.,4.,4.))?);
    let uv_line = Curve::from(Line::create_line_segment(2, Vec3::new(2.5,-2.5,0.), Vec3::new(4.5,0.5,0.), None)?);
    let uv_spline = Curve::from(BSplineCurve::create_line_segment(2, Vec3::new(4.5,0.5,0.), Vec3::new(3.5,-1.5,0.))?);
    let bounded = Surface::from(CurveBoundedSurface::new(basis.clone(), vec![spatial], vec![uv_line, uv_spline.clone()], false)?);
    let mut writer = begin(FileType::Ascii);
    typed_surface(&mut writer, &bounded, 36)?;
    capture_surface(kernel, "bounded-mixed-ascii", writer, 36, regular, true)?;

    let inner = Surface::from(CurveBoundedSurface::new(basis.clone(), vec![], vec![uv_spline], true)?);
    let outer = Surface::from(CurveBoundedSurface::new(inner, vec![], vec![], true)?);
    let mut writer = begin(FileType::Binary);
    typed_surface(&mut writer, &outer, 36)?;
    capture_surface(kernel, "bounded-nested-le", writer, 36, regular, true)?;

    let mut oversized = begin(FileType::ByteSwap);
    oversized.write_type(CURVE_BOUNDED_SURFACE_TYPE, None);
    oversized.write_longs(&[i64::MAX as u64 / 2, 4]);
    oversized.write_boolean(1);
    typed_surface(&mut oversized, &basis, 36)?;
    capture_surface(kernel, "bounded-oversized-be", oversized, 36, &[], false)?;

    let parameters = [(-0.5, -0.75), (0., 0.), (0.725, 0.8), (1.25, 1.5), (1.7, -0.875)];
    for (name, format, rational, last_u) in [
        ("power-polynomial-ascii", FileType::Ascii, false, 2),
        ("power-rational-le", FileType::Binary, true, 2),
        ("power-degree-split-be", FileType::ByteSwap, true, 3),
    ] {
        let mut writer = begin(format);
        write_power_basis(&mut writer, rational, last_u);
        capture_surface(kernel, name, writer, 36, &parameters, true)?;
    }
    Ok(())
}

fn write_power_basis(writer: &mut DatabaseWriter, rational: bool, last_u: usize) {
    writer.write_type(B_SPLINE_SURFACE_TYPE, None);
    // Last control indices (last_u, 1), derivative degrees (2, 1), form 10.
    if writer.file_type() == FileType::Ascii {
        writer.out_str("2 1\n2 1\n0\n1\n10\n");
    } else {
        writer.write_longs(&[last_u as u64, 1]);
        for value in [2, 1, i16::from(rational)] {
            writer.write_short(value);
        }
        writer.write_longs(&[1, 10]);
    }
    for i in 0..=last_u {
        for j in 0..=1 {
            let x = 0.5 + i as f64 + 0.25 * j as f64;
            let y = 0.25 - 0.5 * i as f64 + 0.125 * j as f64;
            let z = (i + j) as f64 / 8.;
            if rational {
                let weight = if i == 0 && j == 0 { 1. } else { (i + j) as f64 / 32. };
                writer.reals(&[x, y, z, weight]);
            } else {
                writer.reals(&[x, y, z]);
            }
        }
    }
    for value in [-0.5, -0.5, -0.5].into_iter().chain(std::iter::repeat_n(1.25, last_u + 1)) {
        writer.reals(&[value]);
    }
    for value in [-0.75, -0.75, 1.5, 1.5] {
        writer.reals(&[value]);
    }
}

fn capture_offset_surfaces(kernel: &Kernel, regular: &[(f64, f64)]) -> Result<(), Box<dyn Error>> {
    let curved = Surface::from(spline(1, false)?);
    let offset = Surface::from(OffsetSurface::new(kernel, 0.2, curved.clone(), true, 0)?);
    let mut writer = begin(FileType::Ascii);
    typed_surface(&mut writer, &offset, 36)?;
    capture_surface(kernel, "offset-curved-ascii", writer, 36, regular, true)?;

    let extension = Surface::from(rectangular_patch([1., -4., 6., 2.], 7.)?);
    let mut writer = begin(FileType::ByteSwap);
    offset_header(&mut writer, -0.35, false, false, true, true);
    typed_surface(&mut writer, &curved, 36)?;
    typed_surface(&mut writer, &extension, 36)?;
    capture_surface(kernel, "offset-extension-clamp-be", writer, 36,
        &[(3., -1.), (5.5, 1.5), (7., -5.), (3., 9.)], true)?;

    let mut writer = begin(FileType::Binary);
    offset_header(&mut writer, 0.2, true, true, false, false);
    typed_surface(&mut writer, &curved, 36)?;
    capture_surface(kernel, "offset-wrap-le", writer, 36, &[(2.75, -1.), (8.75, -1.), (-3.25, -1.)], true)?;

    let flat = Surface::from(rectangular_patch([2., -3., 5., 1.], 0.)?);
    let mut writer = begin(FileType::Binary);
    offset_header(&mut writer, 0.2, true, false, false, false);
    typed_surface(&mut writer, &flat, 36)?;
    capture_surface(kernel, "offset-ruled-extension-le", writer, 36, &[(3., -1.), (6.5, -1.25), (1.25, 2.125)], true)?;

    let mut writer = begin(FileType::ByteSwap);
    offset_header(&mut writer, -0.2, false, false, false, false);
    offset_header(&mut writer, 0.2, false, false, false, true);
    typed_surface(&mut writer, &curved, 36)?;
    typed_surface(&mut writer, &extension, 36)?;
    capture_surface(kernel, "offset-nested-cancel-be", writer, 36, &[(4., 0.5), (5.5, 1.5)], true)?;

    let mut writer = begin(FileType::ByteSwap);
    offset_header(&mut writer, 0.15, false, false, false, false);
    write_power_basis(&mut writer, true, 2);
    capture_surface(kernel, "offset-power-be", writer, 36, &[(0., 0.), (0.25, 0.8), (0.95, 0.85)], true)?;

    let net = [0., 0.5, 1.5, 2.].iter().map(|&x| {
        [0., 1.].iter().map(|&y| CPoint::new(x, y, 0., 1.)).collect()
    }).collect();
    let broken = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(
        net, 1, 1, vec![0., 0., 0.5, 0.5, 1., 1.], vec![0., 0., 1., 1.],
    )?, false));
    for (name, distance) in [("offset-zero-break-be", 0.), ("offset-positive-break-be", 0.25)] {
        let mut writer = begin(FileType::ByteSwap);
        offset_header(&mut writer, distance, false, false, false, false);
        typed_surface(&mut writer, &broken, 36)?;
        capture_surface(kernel, name, writer, 36, &[(0.25, 0.25), (0.5, 0.25), (0.75, 0.25)], true)?;
    }

    let mut truncated = begin(FileType::Binary);
    offset_header(&mut truncated, 0.2, true, false, false, true);
    typed_surface(&mut truncated, &curved, 36)?;
    capture_surface(kernel, "offset-extension-truncated-le", truncated, 36, &[], false)?;
    Ok(())
}

fn offset_header(writer: &mut DatabaseWriter, distance: f64, allow: bool, periodic_u: bool, periodic_v: bool, has_extension: bool) {
    writer.write_type(OFFSET_SURFACE_TYPE, None);
    writer.reals(&[distance]);
    for flag in [allow, periodic_u, periodic_v, has_extension] {
        writer.write_boolean(i32::from(flag));
    }
}

fn rectangular_patch(domain: [f64; 4], elevation: f64) -> Result<BSplineSurface, Box<dyn Error>> {
    let [u0, v0, u1, v1] = domain;
    let net = [u0, u1].iter().map(|&u| {
        [v0, v1].iter().map(|&v| CPoint::new(u, v, elevation, NOW)).collect()
    }).collect();
    Ok(BSplineSurface::from_nurb(srf_basic::Surface::new(net, 1, 1, vec![u0, u0, u1, u1], vec![v0, v0, v1, v1])?, false))
}

pub fn probe(charts: bool) -> Result<(), Box<dyn Error>> {
    let mut arguments = std::env::args().skip(2);
    let version = arguments.next().ok_or("missing version")?.parse::<u64>()?;
    let encoding = FileType::from_code(arguments.next().ok_or("missing encoding")?.parse::<i32>()?)?;
    let jets = arguments.next().ok_or("missing derivative flag")? == "1";
    let parameters = arguments.map(|argument| argument.parse::<f64>()).collect::<Result<Vec<_>, _>>()?;
    if parameters.len() % 2 != 0 {
        return Err("surface probe requires UV pairs".into());
    }
    let mut bytes = Vec::new();
    std::io::stdin().read_to_end(&mut bytes)?;
    let mut reader = DatabaseReader::new();
    reader.open_for_read(bytes, encoding);
    reader.set_version(version);
    let header = reader.read_type(false)?;
    let kernel = Kernel::default();
    let surface = Surface::read_from_db(&kernel, header.type_code.ok_or("missing surface type")?, &mut reader, version)?;
    print!("{}", reader.in_stream().unwrap().position());
    domain(&kernel, &surface)?;
    for pair in parameters.chunks_exact(2) {
        if charts {
            let step = Vec2::new(pair[0], pair[1]);
            let uv = surface.convert_uv_from_step_to_nurbs(&kernel, step)?;
            let restored = surface.convert_uv_from_nurbs_to_step(&kernel, uv)?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", uv.x, uv.y, restored.x, restored.y);
        } else {
            surface_sample(&kernel, &surface, pair[0], pair[1], jets)?;
        }
    }
    println!();
    Ok(())
}

fn spline(kind: usize, unclamped: bool) -> Result<BSplineSurface, Box<dyn Error>> {
    let mut points = Vec::new();
    for i in 0..3 {
        let mut row = Vec::new();
        for j in 0..2 {
            let x = i as f64;
            let y = j as f64;
            let z = x * x * 0.3 + y * (x + 1.) / 4.;
            let weight = [1., 0.5, 1.5, 1., 2., 1.][i * 2 + j];
            row.push(match kind {
                0 => CPoint::new(x, y, z, NOW),
                1 => CPoint::new(x * weight, y * weight, z * weight, weight),
                _ if i == 1 && j == 0 => CPoint::new(-0.5, 0., 0., 0.),
                _ => CPoint::new(-x, -y, -z, -1.),
            });
        }
        points.push(row);
    }
    let u = if unclamped { vec![0., 1., 2., 5., 6., 7.] } else { vec![2., 2., 2., 5., 5., 5.] };
    let v = if unclamped { vec![-4., -3., 1., 2.] } else { vec![-3., -3., 1., 1.] };
    Ok(BSplineSurface::from_nurb(srf_basic::Surface::new(points, 2, 1, u, v)?, false))
}

fn begin(file_type: FileType) -> DatabaseWriter {
    DatabaseWriter::open_for_write(file_type).with_round_trip_doubles(true)
}

fn typed_surface(writer: &mut DatabaseWriter, surface: &Surface, version: u64) -> Result<(), Box<dyn Error>> {
    writer.write_type(surface.type_code(), None);
    write_surface(surface, writer, version)?;
    Ok(())
}

fn buffer(name: &str, writer: DatabaseWriter, version: u64) -> DatabaseReader {
    let format = writer.file_type();
    let bytes = writer.into_bytes();
    print!("data-{name}");
    for byte in &bytes {
        print!("\t{byte}");
    }
    println!();
    let mut db = DatabaseReader::new();
    db.open_for_read(bytes, format);
    db.set_version(version);
    db
}

fn capture_surface(kernel: &Kernel, name: &str, writer: DatabaseWriter, version: u64, uv: &[(f64, f64)], jets: bool)
    -> Result<Option<Surface>, Box<dyn Error>>
{
    let mut db = buffer(name, writer, version);
    let header = db.read_type(false)?;
    let result = Surface::read_from_db(kernel, header.type_code.ok_or("missing surface type")?, &mut db, version);
    print!("{name}\t{}\t{version}\t{}", db.file_type().code(), u8::from(result.is_ok()));
    if let Ok(surface) = &result {
        print!("\t{}", db.in_stream().unwrap().position());
        domain(kernel, surface)?;
        print!("\t{}", u8::from(jets));
        for &(u, v) in uv {
            print!("\t{u:.17e}\t{v:.17e}");
            surface_sample(kernel, surface, u, v, jets)?;
        }
    }
    println!();
    Ok(result.ok())
}

fn capture_curve(kernel: &Kernel, name: &str, writer: DatabaseWriter, version: u64, parameters: &[f64])
    -> Result<(), Box<dyn Error>>
{
    let mut db = buffer(name, writer, version);
    let header = db.read_type(true)?;
    let curve = Curve::read_from_db(kernel, header.type_code.unwrap(), &mut db, header.dim.unwrap(), version)?;
    let span = curve.natural_interval();
    print!("{name}\t{}\t{version}\t{}\t{:.17e}\t{:.17e}", db.file_type().code(), db.in_stream().unwrap().position(), span.min(), span.max());
    for &t in parameters {
        print!("\t{t:.17e}");
        vector(curve.evaluate_point(kernel, t)?);
        for &derivative in curve.evaluate(kernel, t, 2, false, false)?.iter().skip(1) {
            vector(derivative);
        }
    }
    println!();
    Ok(())
}

fn domain(kernel: &Kernel, surface: &Surface) -> Result<(), Box<dyn Error>> {
    let uv = surface.natural_uv_domain_with_nurb(kernel)?;
    print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", uv.u_min(), uv.v_min(), uv.u_max(), uv.v_max());
    Ok(())
}

fn surface_sample(kernel: &Kernel, surface: &Surface, u: f64, v: f64, jets: bool) -> Result<(), Box<dyn Error>> {
    let uv = Vec2::new(u, v);
    vector(surface.evaluate_point(kernel, uv)?);
    if jets {
        let d = surface.evaluate(kernel, uv, 1, 1, EvaluateFlags::default())?;
        vector(d[0][0]);
        vector(d[1][0]);
        vector(d[0][1]);
    }
    Ok(())
}

fn vector(v: Vec3) {
    print!("\t{:.17e}\t{:.17e}\t{:.17e}", v.x, v.y, v.z);
}
