use solidcore::{Kernel, Vec3};
use solidcore::curve::{curve::Curve, line::Line};
use solidcore::intersect::curve_class::p8::volume_discontinuity_intervals;
use solidcore::geom::{extent3d::Extent3d, geom_utility::p2::ContinuityType, pseudo_box::PseudoBox};
use solidcore::nurbs::{math::CPoint, spiral::allocate_nurb_volume};
use solidcore::surface::{
    b_spline_volume::{BSplineVolume, VolumeParam},
    volume::{DirectionDiscontinuities, EvalOptions, Volume, VolumeKind},
};

pub(super) fn run() {
    let k = Kernel::default();
    for (name, flat) in [("tilted", false), ("flat-u", true)] {
        let volume = make_volume(flat);
        let parameter_box = Extent3d::from_points(Vec3::new(0., 8.25, 2.), Vec3::new(1., 9., 3.));
        let mut world = Extent3d::new();
        let mut oriented = PseudoBox::new();
        volume.evaluate_bounding_box_simple(&parameter_box, None, Some(&mut world), Some(&mut oriented)).unwrap();
        let coordinates = |p: Vec3| [p.x, p.y, p.z];
        let domain = volume.natural_param_domain();
        super::row(&format!("spline-volume-{name}-bounds"), [domain.min(), domain.max(), world.min(), world.max()]
            .into_iter().flat_map(coordinates)
            .chain(oriented.basis().iter().copied().flat_map(coordinates))
            .chain(oriented.intervals().iter().flat_map(|e| [e.min(), e.max()])));
    }

    let volume = make_volume(false);
    let mut status = vec![];
    for (name, axis) in [("u", VolumeParam::U), ("v", VolumeParam::V), ("w", VolumeParam::W)] {
        let (knots, mults) = volume.knots(axis, None).unwrap();
        let mut report = DirectionDiscontinuities {
            unaligned: false, min_cont: ContinuityType::CInfinity, params: vec![], conts: vec![],
        };
        volume.calculate_continuities_simple(&k, axis, &mut report, false).unwrap();
        super::row(&format!("spline-volume-knots-{name}"), [volume.degree(axis) as f64, report.min_cont as i32 as f64]
            .into_iter().chain(knots.into_iter().zip(mults).zip(report.conts).flat_map(|((u, m), c)| [u, m as f64, c as i32 as f64])));
    }
    status.push(f64::from(volume.has_discontinuities_simple(&k, None, false).unwrap()));
    let bad_box = Extent3d::from_points(Vec3::new(-2., 8., 0.5), Vec3::new(1., 9., 3.));
    status.push(f64::from(volume.evaluate_bounding_box_simple(&bad_box, None, Some(&mut Extent3d::new()), None).is_err()));
    status.push(f64::from(volume.evaluate_simple(Vec3::new(0., 9., 1.), 0, &EvalOptions::default()).is_err()));
    super::row("spline-volume-status", status);
    for (name, point) in [
        ("origin", Vec3::ZERO), ("interior", Vec3::new(-3., 3., 2.25)),
        ("far", Vec3::new(-8., 5., 6.)), ("tie", Vec3::new(0., 0., 0.5)),
    ] {
        let seed = volume.inv_evaluate_guess_point_simple(point).unwrap()[0];
        super::row(&format!("spline-volume-guess-{name}"), [seed.x, seed.y, seed.z]);
    }
    let volume = Volume::new(VolumeKind::BSpline(volume));
    for (name, first, last) in [
        ("interior", Vec3::new(-0.5, 8.8, 0.8), Vec3::new(1.1, 9.2, 3.2)),
        ("boundary", Vec3::new(-2., 8.8, 0.8), Vec3::new(3., 9.2, 3.2)),
        ("outside", Vec3::new(-0.5, 10.8, 0.8), Vec3::new(1.1, 11.2, 3.2)),
    ] {
        let curve = Curve::from(Line::from_points(first, last, 3));
        let domain = curve.natural_interval();
        let intervals = volume_discontinuity_intervals(&k, &curve, domain, 1e-7, &volume, true).unwrap();
        super::row(&format!("spline-volume-partition-{name}"), [domain.min(), domain.max()]
            .into_iter().chain(intervals.into_iter().flat_map(|part| [part.min(), part.max()])));
    }
}

fn make_volume(flat: bool) -> BSplineVolume {
    let mut nurb = allocate_nurb_volume([3, 1, 3], [2, 1, 1], [6, 3, 5]).unwrap();
    nurb.knots_mut(0).copy_from_slice(&[-1., -1., -1., 0., 2., 2., 2.]);
    nurb.knots_mut(1).copy_from_slice(&[8., 8., 10., 10.]);
    nurb.knots_mut(2).copy_from_slice(&[0.5, 0.5, 2., 2., 4., 4.]);
    for i in 0..4 {
        for j in 0..2 {
            for k in 0..4 {
                let u = if flat { 0. } else { i as f64 };
                let (v, w) = (j as f64, k as f64);
                let weight = (1 + i + j + k) as f64;
                *nurb.cpt_mut(i, j, k).unwrap() = CPoint::new(weight * (-2. * u + v), weight * (u + v),
                    weight * (w + 0.25 * v), weight);
            }
        }
    }
    BSplineVolume::new(nurb)
}
