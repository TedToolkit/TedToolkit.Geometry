// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{
    Kernel, Vec3,
    curve::{curve::Curve, line::Line, offset_curve::OffsetCurve},
    geom::{
        assert_array::{AssertArray, ObjectKey},
        extent1d::Extent1d,
        extent2d::Extent2d,
        vector2d::Vec2,
    },
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint},
    surface::{
        bend_volume::BendVolume, cone::Cone, curve_bounded_surface::CurveBoundedSurface,
        offset_surface::OffsetSurface, plane::p1::Plane, srf_in_volume::SrfInVolume,
        surface::Surface, twist_volume::TwistVolume, unbend_volume::UnbendVolume,
        volume::{Volume, VolumeKind},
    },
};

fn plane() -> Surface {
    Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1., 1.),
        &Extent2d::from_bounds(0., 0., 1., 1.)).into()
}

fn point_patch() -> Surface {
    let p = CPoint::new(1., 2., 3., 1.);
    BSplineSurface::from_data(1, 1, 1, 1, 3, 3, &[vec![p, p], vec![p, p]],
        &[0., 0., 1., 1.], &[0., 0., 1., 1.]).unwrap().into()
}

fn base() -> Volume { Volume::new(VolumeKind::Base) }
fn bend(radius: f64, tol: f64) -> Volume { Volume::new(VolumeKind::Bend(BendVolume::from_members(radius, tol))) }
fn unbend(radius: f64, tol: f64) -> Volume { Volume::new(VolumeKind::Unbend(UnbendVolume::from_members(radius, tol))) }
fn twist(period: f64, min: f64) -> Volume { Volume::new(VolumeKind::Twist(TwistVolume::from_members(period, min))) }

fn volume_row(name: &str, volume: &Volume) {
    let mut next = 0;
    let mut list = AssertArray::new();
    let result = volume.assert_valid(Some(&mut list), 4, ObjectKey(0), &mut || {
        next += 1;
        Ok(ObjectKey(next))
    }).unwrap();
    report_row(name, result, &list);
}

fn surface_row(k: &Kernel, name: &str, surface: Surface, level: u8) {
    let mut list = AssertArray::new();
    match surface.assert_valid(k, Some(&mut list), level, ObjectKey(0)) {
        Ok(result) => report_row(name, result, &list),
        Err(_) => println!("{name}\t-1"),
    }
}

fn report_row(name: &str, result: bool, list: &AssertArray) {
    print!("{name}\t{}", u8::from(result));
    for entry in list.reports() {
        print!("\t{}\t{}\t{}", entry.reporting_type, entry.test_index, entry.reporter.unwrap().0);
    }
    println!();
}

fn main() {
    let k = Kernel::default();
    volume_row("volume-bend", &bend(2., 1e-5));
    volume_row("volume-bend-zone", &bend(2., 9e-6));
    volume_row("volume-unbend-zone", &unbend(2., 0.));
    volume_row("volume-bad-neutral", &bend(0.01, 0.02));
    volume_row("volume-twist-negative", &twist(-0.25, 0.25));
    volume_row("volume-short-twist", &twist(-0.249, 0.25));
    let mut chain = twist(2., 1e-5);
    chain.add_next_map(bend(2., 9e-6), 2).unwrap();
    chain.add_next_map(twist(-0.249, 0.25), 2).unwrap();
    volume_row("volume-chain", &chain);

    for (name, source, volume, owner) in [
        ("embedded-valid", plane(), bend(2., 1e-5), 3),
        ("embedded-bad-volume", plane(), bend(2., 9e-6), 3),
        ("embedded-point", point_patch(), bend(2., 1e-5), 3),
        ("embedded-both", point_patch(), bend(2., 9e-6), 3),
        ("embedded-borrowed", plane(), bend(2., 1e-5), 0),
    ] {
        let embedded = SrfInVolume::new(&k, source, true, volume, 0, owner).unwrap();
        surface_row(&k, name, embedded.into(), 0);
    }
    let cylinder = || Surface::from(Cone::new_cylinder_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 2.,
        15., 140., 3., false, false, false));
    let offset = |source, distance| OffsetSurface::new(&k, distance, source, true, 0).map(Surface::from);
    for (name, source, distance) in [
        ("offset-plane", plane(), 0.2),
        ("offset-cylinder", cylinder(), 0.2),
        ("offset-collapsed-cylinder", cylinder(), -2.),
    ] {
        surface_row(&k, name, offset(source, distance).unwrap(), 4);
    }

    let mut offsets = plane();
    let mut mixed = plane();
    let mut curve = Curve::from(Line::from_points(Vec3::ZERO, Vec3::X, 3));
    let wrap_curve = |source| OffsetCurve::new(3, source, Extent1d::from_raw(0., 1.), Vec3::Z, 0.1, true).map(Curve::from);
    for index in 0..32 {
        offsets = offset(offsets, 0.1).unwrap();
        mixed = if index % 2 == 0 {
            SrfInVolume::new(&k, mixed, true, base(), 0, 3).unwrap().into()
        } else { offset(mixed, 0.1).unwrap() };
        if index < 31 {
            curve = wrap_curve(curve).unwrap();
        }
    }
    println!("offset-depth\t32\t{}", u8::from(offset(offsets, 0.1).is_err()));
    println!("mixed-depth\t32\t{}", u8::from(SrfInVolume::new(&k, mixed, true, base(), 0, 3).is_err()));
    let wrap_trim = |curve| CurveBoundedSurface::new(plane(), vec![curve], vec![], true);
    let accepted = wrap_trim(curve.clone()).is_ok();
    let refused = wrap_trim(wrap_curve(curve).unwrap()).is_err();
    println!("trim-depth\t{}\t{}", u8::from(accepted), u8::from(refused));
    let mut maps = base();
    for _ in 1..32 {
        maps.add_next_map(base(), 2).unwrap();
    }
    let embedded = |maps| SrfInVolume::new(&k, plane(), true, maps, 0, 3);
    let accepted = embedded(maps.clone()).is_ok();
    maps.add_next_map(base(), 2).unwrap();
    let refused = embedded(maps.clone()).is_err();
    println!("volume-depth\t{}\t{}\t{}", u8::from(accepted), u8::from(refused),
        u8::from(maps.add_next_map(base(), 2).is_err()));
}
