// Replays the equal-area and planar contact-order cases from blend/fillet_section/section.rs.
use solidcore::{
    Kernel, Point3, Vec3,
    blend::fillet_section::{
        form::gn_form,
        section::{ArcSection, GN_THUMBWEIGHT_EQUAL_AREA, GnSectionFsg},
        series::Trunc,
        station::{StationOptions, gn_solve_station_with},
    },
    eval::{Curve, CurveEval},
    math::Point2,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface,
        b_spline_surface_n_lib::p2::EvaluateFlags, crv_basic::Curve as NurbCurve, knots::Side,
        math::{CPoint, NOW}, srf_basic::Surface as NurbSurface},
    surface::{
        procedural_blend::{BlendDefinitionInput, ProceduralBlend, chamfer::{ChamferDefinition, ChamferSize},
            convert::{from_record, to_record}},
        surface::Surface,
    },
};
use std::{error::Error, f64::consts::{FRAC_PI_2, FRAC_PI_3}};

pub fn run() -> Result<(), Box<dyn Error>> {
    run_on_worker(cases)
}

pub fn run_equal_area_spline_rounds() -> Result<(), Box<dyn Error>> {
    run_on_worker(|| {
        for (mode, order) in [("polynomial", 2), ("curved-leader", 3), ("two-splines", 4)] {
            certified_spline_support_round(mode, order, GN_THUMBWEIGHT_EQUAL_AREA)?;
        }
        Ok(())
    })
}

pub fn run_spline_round_knot_crossing() -> Result<(), Box<dyn Error>> {
    run_on_worker(|| {
        for mode in ["smooth-knot", "split-knot", "jump-knot", "c1-knot"] {
            certified_spline_support_round(mode, 2, 0.3)?;
        }
        for mode in ["jump-knot", "c1-knot"] {
            certified_spline_support_round(mode, 3, 0.3)?;
        }
        Ok(())
    })
}

fn run_on_worker(cases: fn() -> Result<(), Box<dyn Error>>) -> Result<(), Box<dyn Error>> {
    // Evaluating the rolling-ball station keeps several derivative tables on the stack.
    let worker = std::thread::Builder::new().stack_size(32 << 20)
        .spawn(move || cases().map_err(|error| error.to_string()))?;
    worker.join().map_err(|_| "High-order round reference panicked")??;
    Ok(())
}

fn cases() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    for order in 2..=4 {
        print!("area-{order}");
        for wedge in [0.05, 0.3, 1., FRAC_PI_2, 2., 2.5, 3., 3.1] {
            print!("\t{:.17e}", GnSectionFsg::equal_area_thumbweight(order, wedge)?);
        }
        println!();
        for (name, weight) in [("negative", -3.5), ("positive", 0.35)] {
            section(order, name, weight)?;
        }
        for (name, wedge) in [("square", FRAC_PI_2), ("acute", FRAC_PI_3)] {
            for (mode, thumbweight) in [("equal-area", GN_THUMBWEIGHT_EQUAL_AREA), ("fixed", 0.3)] {
                planar(&k, order, name, wedge, mode, thumbweight)?;
            }
        }
        observe_station(&k, "curved", order, 0, false, false)?;
        for (shape, cylinder) in [("graph", false), ("cylinder", true)] {
            for (mode, thumbweight) in [("equal-area", GN_THUMBWEIGHT_EQUAL_AREA), ("fixed", 0.3)] {
                moving_definition(&k, order, shape, cylinder, mode, thumbweight)?;
            }
        }
    }
    observe_station(&k, "extended", 4, 0, true, false)?;
    observe_station(&k, "knot-left", 3, -1, false, false)?;
    observe_station(&k, "knot-right", 3, 1, false, false)?;
    observe_station(&k, "square", 4, 0, false, true)?;
    observe_station(&k, "rational-cylinder", 4, 0, false, false)?;
    moving_definition(&k, 3, "knot", false, "fixed", 0.2)?;
    for (shape, cylinder) in [("graph", false), ("cylinder", true)] {
        for mode in ["constant", "law", "law-knot"] {
            moving_definition(&k, 1, shape, cylinder, mode, 0.)?;
        }
        for mode in ["setbacks", "angle", "chord"] {
            moving_definition(&k, 0, shape, cylinder, mode, 0.)?;
        }
    }
    moving_definition(&k, 0, "knot", false, "setbacks", 0.)?;
    for mode in ["setbacks", "angle", "chord"] {
        let sizes = chamfer_sizes(mode, false)?.ok_or("missing chamfer")?;
        let [first, second] = sizes.setbacks();
        let offsets = sizes.offsets()?;
        let [back_first, back_second] = ChamferDefinition::of_offsets(offsets, sizes.wedge)?.setbacks();
        let [off_first, off_second] = offsets;
        println!("chamfer-size-{mode}\t{first:.17e}\t{second:.17e}\t{off_first:.17e}\t{off_second:.17e}\t{back_first:.17e}\t{back_second:.17e}");
    }
    chamfer_refusals();
    certified_planar_blend_face(0, 0., "face-chamfer", None)?;
    certified_planar_blend_face(1, 0., "face-circular-round", None)?;
    certified_planar_blend_face(1, 0., "face-affine-radius", Some(&[0.32, 0.53]))?;
    certified_planar_blend_face(1, 0., "face-quadratic-radius", Some(&[0.32, 0.38, 0.53]))?;
    certified_planar_blend_face(1, 0., "face-multispan-radius", Some(&[0.32, 0.38, 0.48, 0.53]))?;
    for paired in [false, true] {
        for positive in [false, true] {
            certified_cylindrical_blend_face(paired, positive, 0, 0., "")?;
            certified_cylindrical_blend_face(paired, positive, 1, 0., "")?;
        }
        for rational in [false, true] {
            certified_cylindrical_radius_face(paired, rational)?;
        }
    }
    for order in 2..=4 {
        for (mode, weight) in [("fixed", 0.3), ("equal-area", GN_THUMBWEIGHT_EQUAL_AREA)] {
            certified_planar_blend_face(order, weight, &format!("face-high-order-{order}-{mode}"), None)?;
            for paired in [false, true] {
                certified_cylindrical_blend_face(paired, mode == "fixed", order, weight, mode)?;
            }
        }
    }
    for mode in ["polynomial", "rational", "two-splines", "curved-leader", "radius-law", "curved-radius-law"] {
        certified_spline_support_round(mode, 1, 0.)?;
    }
    for (mode, order, weight) in [("polynomial", 2, 0.3), ("two-splines", 3, -0.35), ("curved-leader", 4, 0.3)] {
        certified_spline_support_round(mode, order, weight)?;
    }
    Ok(())
}

fn certified_planar_blend_face(order: usize, thumbweight: f64, name: &str, radii: Option<&[f64]>) -> Result<(), Box<dyn Error>> {
    use solidcore::{blend::fillet_section::section::GnLawRound, intersect::surface_intersector::p1::TsectPnt};

    let mut k = Kernel::default();
    let first = Surface::from(BSplineSurface::create_bilinear_surface(Point3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y)?);
    let second = Surface::from(BSplineSurface::create_bilinear_surface(Point3::ZERO, Vec3::Y, Vec3::Z, Vec3::Y + Vec3::Z)?);
    let sizes = ChamferDefinition::new(ChamferSize::Distances([0.61, 0.47]), FRAC_PI_2)?;
    let [a, b] = if order == 0 { sizes.offsets()? } else { [radii.map_or(0.47, |r| r[0]); 2] };
    let a1 = radii.and_then(|r| r.last().copied()).unwrap_or(a);
    let b1 = radii.and_then(|r| r.last().copied()).unwrap_or(b);
    let mut guide = BSplineCurve::create_line_segment(3, Point3::new(b, 0.2, a), Point3::new(b1, 0.8, a1))?;
    let mut first_rail = BSplineCurve::create_line_segment(3, Point3::new(b, 0.2, 0.), Point3::new(b1, 0.8, 0.))?;
    let mut second_rail = BSplineCurve::create_line_segment(3, Point3::new(0., 0.2, a), Point3::new(0., 0.8, a1))?;
    let mut first_seed = first_rail.clone();
    let mut second_seed = BSplineCurve::create_line_segment(3, Point3::new(0.2, a, 0.), Point3::new(0.8, a1, 0.))?;
    let law = if let Some(radii) = radii {
        let (degree, knots) = match radii.len() {
            2 => (1, vec![0., 0., 1., 1.]),
            3 => (2, vec![0., 0., 0., 1., 1., 1.]),
            4 => (2, vec![0., 0., 0., 0.43, 1., 1., 1.]),
            _ => return Err("unexpected planar radius law fixture".into()),
        };
        let points = radii.iter().map(|&r| CPoint::new(r, 0., 0., NOW)).collect();
        Some(BSplineCurve::from_nurb(NurbCurve::new(points, degree, knots)?, 3, false))
    } else { None };
    let leader = BSplineCurve::create_line_segment(3, Point3::new(0., 0.2, 0.), Point3::new(0., 0.8, 0.))?;
    let points = [0., 1.].map(|s| {
        let mut point = TsectPnt { curve_parameter: s, ..TsectPnt::default() };
        point.user_doubles[0] = s;
        point
    });
    let law_round = law.as_ref().map(|law| GnLawRound { leader: &leader, law, points: &points, range: None });
    let rails = [&mut first_rail, &mut second_rail];
    let seeds = [&mut first_seed, &mut second_seed];
    let blend = match order {
        0 => GnSectionFsg::chord().build_chord(&k, &guide, rails, 1e-7, [&first, &second], seeds, [a, b], sizes)?,
        1 => {
            let options = ArcSection { approximate_arcs: false, ..ArcSection::default() };
            GnSectionFsg::circle(options).build_given_ball(&k, &mut guide, rails, 1e-7, [&first, &second], seeds, a, law_round.as_ref())?
        }
        _ => GnSectionFsg::new(order, thumbweight)
            .build_given_ball(&k, &mut guide, rails, 1e-7, [&first, &second], seeds, a, None)?,
    }.ok_or("native blend builder refused two planar rails")?;
    replay_certified_face(&mut k, blend, name)
}

fn certified_cylindrical_blend_face(paired: bool, positive: bool, order: usize,
    thumbweight: f64, mode: &str) -> Result<(), Box<dyn Error>> {
    use solidcore::{geom::axis2_placement::Axis2Placement, nurbs::b_spline_curve::NurbCircleParam};
    let mut k = Kernel::default();
    let radius = 2.0;
    let ball = 0.4;
    let second_offset = if order == 0 { 0.3 } else { ball };
    let half = (radius - ball) * std::f64::consts::FRAC_1_SQRT_2;
    let axis = if paired { Point3::new(2. * half, 0., 0.) } else { Point3::ZERO };
    let plane_y = half - second_offset;
    let sign = if positive { 1.0 } else { -1.0 };
    let center = if paired { Point3::new(half, sign * half, 0.2) } else { Point3::new(sign * half, half, 0.2) };
    let first_angle = if positive { 0. } else if paired { 270. } else { 90. };
    let second_angle = if positive { 90. } else { 180. };
    let cylinder = |origin: Point3, radius: f64, angle: f64| -> Result<Surface, Box<dyn Error>> {
        let frame = Axis2Placement::new(origin, Vec3::X, Vec3::Y);
        Ok(Surface::from(BSplineSurface::create_cone_patch(&frame, radius, radius, angle, angle + 90.,
            1., NurbCircleParam::Quadratic)?))
    };
    let first = cylinder(Point3::ZERO, radius, first_angle)?;
    let second = if paired { cylinder(axis, radius - ball + second_offset, second_angle)? } else {
        let origin = Point3::new(-3., plane_y, 0.);
        Surface::from(BSplineSurface::create_bilinear_surface(origin,
            origin + Vec3::Z, origin + 6. * Vec3::X, origin + Vec3::Z + 6. * Vec3::X)?)
    };
    let shift = Vec3::new(0., 0., 0.6);
    let mut guide = BSplineCurve::create_line_segment(3, center, center + shift)?;
    let radial = Vec3::new(center.x, center.y, 0.).unitize()?;
    let foot_a = center + ball * radial;
    let foot_b = if paired {
        center + second_offset * Vec3::new(center.x - axis.x, center.y, 0.).unitize()?
    } else {
        Point3::new(center.x, plane_y, center.z)
    };
    let mut first_rail = BSplineCurve::create_line_segment(3, foot_a, foot_a + shift)?;
    let mut second_rail = BSplineCurve::create_line_segment(3, foot_b, foot_b + shift)?;
    let chart = first.natural_uv_domain_with_nurb(&k)?;
    let uv_a = chart.evaluate(0.5, 0.2);
    let uv_b = chart.evaluate(0.5, 0.8);
    let mut first_seed = BSplineCurve::create_line_segment(3, Point3::new(uv_a.x, uv_a.y, 0.), Point3::new(uv_b.x, uv_b.y, 0.))?;
    let chart = second.natural_uv_domain_with_nurb(&k)?;
    let seed = |z: f64| if paired { chart.evaluate(0.5, z) } else { chart.evaluate(z, (center.x + 3.) / 6.) };
    let uv_a = seed(0.2);
    let uv_b = seed(0.8);
    let mut second_seed = BSplineCurve::create_line_segment(3, Point3::new(uv_a.x, uv_a.y, 0.), Point3::new(uv_b.x, uv_b.y, 0.))?;
    let options = ArcSection { approximate_arcs: false, ..ArcSection::default() };
    let read_seed = |s: &Surface, uv: &BSplineCurve| -> Result<Point3, Box<dyn Error>> {
        let p = uv.evaluate_point(0.)?;
        Ok(s.evaluate_point(&k, Point2::new(p.x, p.y))?)
    };
    let a_error = (read_seed(&first, &first_seed)? - foot_a).length();
    let b_error = (read_seed(&second, &second_seed)? - foot_b).length();
    let rails = [&mut first_rail, &mut second_rail];
    let seeds = [&mut first_seed, &mut second_seed];
    let blend = match order {
        0 => {
            let offsets = [ball, second_offset];
            let sizes = ChamferDefinition::of_offsets(offsets, FRAC_PI_2)?;
            GnSectionFsg::chord().build_chord(&k, &guide, rails, 1e-7, [&first, &second], seeds, offsets, sizes)?
        }
        1 => GnSectionFsg::circle(options)
            .build_given_ball(&k, &mut guide, rails, 1e-7, [&first, &second], seeds, ball, None)?,
        _ => GnSectionFsg::new(order, thumbweight)
            .build_given_ball(&k, &mut guide, rails, 1e-7, [&first, &second], seeds, ball, None)?,
    }.ok_or_else(|| format!("native blend builder refused {paired} {positive} G{order}; seed deviations {a_error} {b_error}"))?;
    let family = if paired { "cylinders" } else { "plane-cylinder" };
    let branch = if positive { "positive" } else { "negative" };
    let name = match order {
        0 => format!("face-{family}-chamfer-{branch}"),
        1 => format!("face-{family}-{branch}"),
        _ => format!("face-{family}-{order}-{mode}"),
    };
    replay_certified_face(&mut k, blend, &name)
}

fn certified_cylindrical_radius_face(paired: bool, rational: bool) -> Result<(), Box<dyn Error>> {
    use solidcore::{blend::fillet_section::section::GnLawRound, geom::axis2_placement::Axis2Placement,
        intersect::surface_intersector::p1::TsectPnt, nurbs::b_spline_curve::NurbCircleParam};
    let mut k = Kernel::default();
    let q = 1.6 * std::f64::consts::FRAC_1_SQRT_2;
    let plane_y = q - 0.4;
    let axis = Point3::new(2. * q, 0., 0.);
    let cylinder = |origin, angle| -> Result<Surface, Box<dyn Error>> {
        let frame = Axis2Placement::new(origin, Vec3::X, Vec3::Y);
        Ok(Surface::from(BSplineSurface::create_cone_patch(&frame, 2., 2., angle, angle + 90.,
            1., NurbCircleParam::Quadratic)?))
    };
    let first = cylinder(Point3::ZERO, 0.)?;
    let second = if paired { cylinder(axis, 90.)? } else {
        let origin = Point3::new(-3., plane_y, 0.);
        Surface::from(BSplineSurface::create_bilinear_surface(origin,
            origin + Vec3::Z, origin + 6. * Vec3::X, origin + Vec3::Z + 6. * Vec3::X)?)
    };
    let law = if rational {
        let points = [(0.39, 1.), (0.41, 0.84), (0.405, 1.07), (0.43, 0.95)].into_iter()
            .map(|(r, w)| CPoint::new(r * w, 0., 0., w)).collect();
        BSplineCurve::from_nurb(NurbCurve::new(points, 2, vec![0., 0., 0., 0.47, 1., 1., 1.])?, 3, false)
    } else {
        BSplineCurve::create_line_segment(3, Point3::new(0.39, 0., 0.), Point3::new(0.43, 0., 0.))?
    };
    let read_station = |s: f64| -> Result<_, Box<dyn Error>> {
        let r = law.evaluate_point(s)?.x;
        let offset = 2. - r;
        let z = 0.2 + 0.6 * s;
        let center = if paired {
            Point3::new(q, (offset * offset - q * q).sqrt(), z)
        } else {
            let y = plane_y + r;
            Point3::new((offset * offset - y * y).sqrt(), y, z)
        };
        let radial = center - Point3::new(0., 0., z);
        let a = center + radial * (r / offset);
        let b = if paired {
            center + (radial - axis) * (r / offset)
        } else { Point3::new(center.x, plane_y, z) };
        let quarter = |angle: f64| {
            let h = (0.5 * angle).tan();
            h / (std::f64::consts::FRAC_1_SQRT_2 + h * (1. - std::f64::consts::FRAC_1_SQRT_2))
        };
        let uva = first.natural_uv_domain_with_nurb(&k)?.evaluate(quarter(a.y.atan2(a.x)), z);
        let uvb = if paired {
            second.natural_uv_domain_with_nurb(&k)?.evaluate(quarter(b.y.atan2(b.x - axis.x) - FRAC_PI_2), z)
        } else {
            second.natural_uv_domain_with_nurb(&k)?.evaluate(z, (b.x + 3.) / 6.)
        };
        Ok((center, a, b, Point3::new(uva.x, uva.y, 0.), Point3::new(uvb.x, uvb.y, 0.)))
    };
    let (c0, a0, b0, u0, v0) = read_station(0.)?;
    let (c1, a1, b1, u1, v1) = read_station(1.)?;
    let mut guide = BSplineCurve::create_line_segment(3, c0, c1)?;
    let mut rail_a = BSplineCurve::create_line_segment(3, a0, a1)?;
    let mut rail_b = BSplineCurve::create_line_segment(3, b0, b1)?;
    let mut seed_a = BSplineCurve::create_line_segment(3, u0, u1)?;
    let mut seed_b = BSplineCurve::create_line_segment(3, v0, v1)?;
    let leader = BSplineCurve::create_line_segment(3, Point3::new(0., 0., 0.2), Point3::new(0., 0., 0.8))?;
    let points = [0., 1.].map(|s| {
        let mut point = TsectPnt { curve_parameter: s, ..TsectPnt::default() };
        point.user_doubles[0] = s;
        point
    });
    let law_round = GnLawRound { leader: &leader, law: &law, points: &points, range: None };
    let options = ArcSection { approximate_arcs: false, ..ArcSection::default() };
    let blend = GnSectionFsg::circle(options).build_given_ball(&k, &mut guide, [&mut rail_a, &mut rail_b],
        1e-7, [&first, &second], [&mut seed_a, &mut seed_b], 0.39, Some(&law_round))?
        .ok_or_else(|| format!("native radius law builder refused {paired} {rational}"))?;
    let family = if paired { "cylinders" } else { "plane-cylinder" };
    let mode = if rational { "rational" } else { "linear" };
    replay_certified_face(&mut k, blend, &format!("face-{family}-radius-{mode}"))
}

fn certified_spline_support_round(mode: &str, order: usize, weight: f64) -> Result<(), Box<dyn Error>> {
    spline_support_round(mode, order, weight, None)
}

pub(crate) fn replay_varying_equal_area_round(visit: fn(&Kernel, Surface) -> Result<(), Box<dyn Error>>)
    -> Result<(), Box<dyn Error>>
{
    spline_support_round("polynomial", 2, GN_THUMBWEIGHT_EQUAL_AREA, Some(visit))
}

pub(crate) fn replay_variable_radius_round(visit: fn(&Kernel, Surface) -> Result<(), Box<dyn Error>>)
    -> Result<(), Box<dyn Error>>
{
    spline_support_round("radius-law", 1, 0., Some(visit))
}

pub(crate) fn replay_spline_chamfer(mode: &str, visit: fn(&Kernel, Surface) -> Result<(), Box<dyn Error>>)
    -> Result<(), Box<dyn Error>>
{
    spline_support_round(mode, 0, 0., Some(visit))
}

fn spline_support_round(mode: &str, order: usize, weight: f64,
    visit: Option<fn(&Kernel, Surface) -> Result<(), Box<dyn Error>>>) -> Result<(), Box<dyn Error>>
{
    use solidcore::{blend::fillet_section::section::GnLawRound, intersect::surface_intersector::p1::TsectPnt};
    let mut k = Kernel::default();
    let radius = 0.25;
    let chamfer = if order == 0 {
        Some(ChamferDefinition::new(ChamferSize::Distances([0.31, 0.20]), FRAC_PI_2)?)
    } else { None };
    let offsets = if let Some(sizes) = &chamfer { sizes.offsets()? } else { [radius; 2] };
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let rows = (0..=2).map(|i| (0..=2).map(|j| {
        let x = f64::from(i);
        let y = f64::from(j);
        let z = (if i == 2 { 0.55 } else { 0. }) + 0.024 * x * y + if j == 2 { 0.025 } else { 0. };
        let w = if mode == "polynomial" { 1. } else { 1. + 0.027 * f64::from((i + 2 * j) % 4) };
        CPoint::new(x * w, y * w, z * w, w)
    }).collect()).collect();
    let crossing_mode = matches!(mode, "smooth-knot" | "split-knot" | "jump-knot" | "c1-knot");
    let first_net = if crossing_mode {
        let degree = match mode {
            "smooth-knot" => 6,
            "split-knot" => 4,
            "jump-knot" => 3,
            _ => 2,
        };
        let pair_count = (degree * (degree - 1) / 2) as f64;
        let v_knots: Vec<_> = [vec![0.; degree + 1], vec![0.5], vec![1.; degree + 1]].concat();
        let rows = (0..=2).map(|i| (0..=degree + 1).map(|j| {
            let active = &v_knots[j + 1..j + degree + 1];
            let y = 2. * active.iter().sum::<f64>() / degree as f64;
            let mut pairs = 0.;
            for (k, a) in active.iter().enumerate() {
                pairs += active[k + 1..].iter().map(|b| a * b).sum::<f64>();
            }
            let x = f64::from(i);
            let z = (if i == 2 { 0.55 } else { 0. }) + 0.024 * x * y
                + 0.025 * pairs / pair_count + if j == degree + 1 { 0.008 } else { 0. };
            CPoint::new(x, y, z, NOW)
        }).collect()).collect();
        NurbSurface::new(rows, 2, degree, knots.clone(), v_knots)?
    } else {
        NurbSurface::new(rows, 2, 2, knots.clone(), knots.clone())?
    };
    let first = Surface::from(BSplineSurface::from_nurb(first_net, false));
    let base = Point3::new(0.74, 0., -1.);
    let second = if mode == "two-splines" {
        let rows = (0..=2).map(|i| (0..=2).map(|j| {
            let y = f64::from(i);
            let z = -1. + 1.25 * f64::from(j);
            CPoint::new(0.74 + 0.025 * y * z + if i == 2 { 0.015 } else { 0. }, y, z, NOW)
        }).collect()).collect();
        Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 2, 2, knots.clone(), knots)?, false))
    } else {
        Surface::from(BSplineSurface::create_bilinear_surface(base, base + 2. * Vec3::Y,
            base + 2.5 * Vec3::Z, base + 2. * Vec3::Y + 2.5 * Vec3::Z)?)
    };
    let curved = matches!(mode, "curved-leader" | "curved-radius-law");
    let initial = if curved {
        let points = [(0.4, 0.4, 1.), (0.59, 0.432, 1.01), (0.9, 0.459, 0.99), (1.24, 0.419, 1.015), (1.4, 0.4, 1.)]
            .into_iter().map(|(y, z, w)| CPoint::new(w, y * w, z * w, w)).collect();
        BSplineCurve::from_nurb(NurbCurve::new(points, 3, vec![0., 0., 0., 0., 0.57, 1., 1., 1., 1.])?, 3, false)
    } else {
        BSplineCurve::create_line_segment(3, Point3::new(1., 0.4, 0.4), Point3::new(1., 1.4, 0.4))?
    };
    let law = if matches!(mode, "radius-law" | "curved-radius-law") {
        let points = [(0.25, 1.), (0.259, 0.96), (0.253, 1.02), (0.275, 0.98)].into_iter()
            .map(|(r, w)| CPoint::new(r * w, 0., 0., w)).collect();
        Some(BSplineCurve::from_nurb(NurbCurve::new(points, 2, vec![0., 0., 0., 0.46, 1., 1., 1.])?, 3, false))
    } else { None };
    let station = |s: f64| -> Result<_, Box<dyn Error>> {
        let y = initial.evaluate_point(s)?.y * 0.5;
        let r = if let Some(law) = &law { [law.evaluate_point(s)?.x; 2] } else { offsets };
        let opts = StationOptions { law: None, top: 0, sides: None, before: false };
        let (st, _) = gn_solve_station_with(&k, [&first, &second], &initial, s, [0.52, y, y, 0.57],
            r, [1., 1.], Trunc::new(0, 0)?, 1e-10, opts).0?;
        let point = |v: &solidcore::blend::fillet_section::series::VSer<f64>| Point3::new(
            v.a[0].at(0, 0), v.a[1].at(0, 0), v.a[2].at(0, 0));
        Ok((point(&st.v), point(&st.f[0]), point(&st.f[1]),
            Point3::new(st.x[0].at(0, 0), st.x[1].at(0, 0), 0.),
            Point3::new(st.x[2].at(0, 0), st.x[3].at(0, 0), 0.)))
    };
    let (center, a0, b0, ua0, ub0) = station(0.)?;
    let (end, a1, b1, ua1, ub1) = station(1.)?;
    let mut crossing_station = None;
    if crossing_mode {
        let (mut lower, mut upper) = (0., 1.);
        for _ in 0..53 {
            let mid = 0.5 * (lower + upper);
            if station(mid)?.3.y < 0.5 {
                lower = mid;
            } else {
                upper = mid;
            }
        }
        let crossing = 0.5 * (lower + upper);
        println!("face-spline-support-{mode}-g{order}-crossing\t{crossing:.17e}");
        crossing_station = Some(crossing);
    }
    let mut guide = if law.is_some() {
        BSplineCurve::create_line_segment(3, center, end)?
    } else if curved {
        initial.clone()
    } else {
        BSplineCurve::create_line_segment(3, center, center + Vec3::Y)?
    };
    // The native constant-radius builder checks the supplied feet at every leader knot.
    let (_, am, bm, uam, ubm) = station(0.57)?;
    let rail = |start: Point3, middle: Point3, end: Point3| -> Result<BSplineCurve, Box<dyn Error>> {
        if !curved || law.is_some() {
            return Ok(BSplineCurve::create_line_segment(3, start, end)?);
        }
        let points = [start, middle, end].map(|p| CPoint::new(p.x, p.y, p.z, NOW)).to_vec();
        Ok(BSplineCurve::from_nurb(NurbCurve::new(points, 1, vec![0., 0., 0.57, 1., 1.])?, 3, false))
    };
    let mut rail_a = rail(a0, am, a1)?;
    let mut rail_b = rail(b0, bm, b1)?;
    let mut seed_a = rail(ua0, uam, ua1)?;
    let mut seed_b = rail(ub0, ubm, ub1)?;
    if let Some(sizes) = chamfer {
        let blend = GnSectionFsg::chord().build_chord(&k, &guide, [&mut rail_a, &mut rail_b], 2e-6,
            [&first, &second], [&mut seed_a, &mut seed_b], offsets, sizes)?
            .ok_or("native builder refused the spline-supported chamfer")?;
        return visit.ok_or("missing chamfer visitor")?(&k, blend);
    }
    let points = [0., 1.].map(|s| {
        let mut point = TsectPnt { curve_parameter: s, ..TsectPnt::default() };
        point.user_doubles[0] = s;
        point
    });
    let law_round = law.as_ref().map(|law| GnLawRound { leader: &initial, law, points: &points, range: None });
    let options = ArcSection { approximate_arcs: false, ..ArcSection::default() };
    let (name, tolerance, mut section) = if order == 1 {
        (format!("face-spline-support-{mode}"), 1e-7, GnSectionFsg::circle(options))
    } else if weight == GN_THUMBWEIGHT_EQUAL_AREA {
        let name = format!("face-spline-support-{mode}-g{order}-equal-area");
        let section = GnSectionFsg::new(order, weight);
        let start_weight = section.thumbweight_at(&k, (a0 - center).dot(b0 - center) / (radius * radius))?;
        let end_weight = section.thumbweight_at(&k, (a1 - end).dot(b1 - end) / (radius * radius))?;
        if visit.is_none() {
            println!("{name}-weights\t{start_weight:.17e}\t{end_weight:.17e}");
        }
        (name, 2e-5, section)
    } else {
        (format!("face-spline-support-{mode}-g{order}"), 5e-6, GnSectionFsg::new(order, weight))
    };
    let blend = section.build_given_ball(&k, &mut guide, [&mut rail_a, &mut rail_b], tolerance,
        [&first, &second], [&mut seed_a, &mut seed_b], radius, law_round.as_ref())?
        .ok_or_else(|| format!("native builder refused the {mode} spline support case at order {order}"))?;
    if let Some(visit) = visit {
        return visit(&k, blend);
    }
    if matches!(mode, "jump-knot" | "c1-knot") {
        use solidcore::surface::surface::SurfaceKind;
        let SurfaceKind::ProceduralBlend(pb) = blend.kind() else {
            return Err("expected a procedural blend at a knot crossing".into());
        };
        let s = crossing_station.ok_or("missing crossing station")?;
        if mode == "c1-knot" {
            println!("{name}-bound\t{:.17e}", pb.bound());
        }
        print!("{name}-limits");
        for before in [true, false] {
            let jet = pb.evaluate_definition_sided(&k, s, 0.42, 1, 1, before)?;
            for value in [jet[0][0], jet[1][0], jet[0][1]] {
                print_vector(value);
            }
        }
        println!();
    }
    replay_certified_face(&mut k, blend, &name)
}

fn replay_certified_face(k: &mut Kernel, blend: Surface, name: &str) -> Result<(), Box<dyn Error>> {
    use solidcore::topology::brep::sheet::sheet_on;
    use solidcore_convert::brep::{to_kernel_body, to_record as write_body};
    use solidcore_record::brep::{Surface as SurfaceRecord, blend::BlendDefinition};
    let (mut sheet, _) = sheet_on(k, blend, 1e-7)?;
    let (record, _) = write_body(k, &mut sheet)?;
    let rebuilt = to_kernel_body(k, &record, false)?;
    let id = *rebuilt.face_list().first().ok_or("missing imported face")?;
    let face = rebuilt.face(id)?.surface.as_ref().ok_or("missing imported surface")?;
    print!("{name}");
    for (u, v) in [(0., 0.), (0.2, 0.33), (0.43, 0.42), (0.49, 0.7), (0.8, 1.), (1., 0.95)] {
        let jet = face.evaluate_simple(k, Point2::new(u, v), 1, 1, EvaluateFlags::default())?;
        print!("\t{u:.17e}\t{v:.17e}");
        for value in [jet[0][0], jet[1][0], jet[0][1]] {
            print_vector(value);
        }
    }
    println!();
    let mut mismatched = record.clone();
    let SurfaceRecord::Blend { definition } = &mut mismatched.faces[0].surface else {
        return Err("the native face lost its blend record".into());
    };
    let BlendDefinition::Procedural(d) = &mut **definition else {
        return Err("expected a procedural blend".into());
    };
    d.map.a[1] = 0.1;
    d.map.b[1] = 0.8;
    let refusal = to_kernel_body(k, &mismatched, false).is_err();
    println!("{name}-refusal\t{}", u8::from(refusal));
    Ok(())
}

fn chamfer_sizes(mode: &str, at_knot: bool) -> Result<Option<ChamferDefinition>, Box<dyn Error>> {
    let (size, wedge) = match mode {
        "setbacks" if at_knot => (ChamferSize::Distances([0.4, 0.4]), FRAC_PI_2),
        "setbacks" => (ChamferSize::Distances([0.61, 0.47]), FRAC_PI_3),
        "angle" => (ChamferSize::DistanceAngle { distance: 0.43, angle: 0.6 }, FRAC_PI_2),
        "chord" => (ChamferSize::Chord(0.65), 2.0),
        _ => return Ok(None),
    };
    Ok(Some(ChamferDefinition::new(size, wedge)?))
}

fn chamfer_refusals() {
    print!("chamfer-size-refusals");
    for (size, wedge) in [
        (ChamferSize::Distances([f64::NAN, 1.0]), 1.0),
        (ChamferSize::Distances([1.0, -1.0]), 1.0),
        (ChamferSize::Chord(0.0), 1.0),
        (ChamferSize::Chord(1.0), std::f64::consts::PI),
        (ChamferSize::Chord(1.0), f64::INFINITY),
        (ChamferSize::DistanceAngle { distance: 1.0, angle: 2.0 }, 2.0),
        (ChamferSize::Distances([2.0, 0.9]), FRAC_PI_3),
    ] {
        let refused = ChamferDefinition::new(size, wedge).and_then(|sizes| sizes.offsets()).is_err();
        print!("\t{}", u8::from(refused));
    }
    println!();
}

fn section(order: usize, name: &str, weight: f64) -> Result<(), Box<dyn Error>> {
    let mut jets = [
        [Vec3::new(1., -2., 3.), Vec3::new(-2., 0.4, 1.1), Vec3::new(0.7, -1.2, 0.5),
            Vec3::new(-0.5, 0.9, 1.6), Vec3::new(1.3, 0.8, -0.8)],
        [Vec3::new(4., 1., -1.), Vec3::new(1.2, 1.3, -0.6), Vec3::new(0.3, 0.2, -1.6),
            Vec3::new(0.6, -0.5, 0.8), Vec3::new(-0.7, 1.1, 0.3)],
    ];
    for rail in &mut jets {
        for (jet, factorial) in rail.iter_mut().zip([1., 1., 2., 6., 24.]) {
            *jet = *jet / factorial;
        }
    }
    let form = gn_form(order, weight);
    let count = form.w.len();
    let homogeneous: Vec<[f64; 4]> = (0..count).map(|j| {
        let numerator = (0..2).flat_map(|f| (0..=order).map(move |i| (f, i)))
            .fold(Vec3::ZERO, |sum, (f, i)| sum + jets[f][i] * form.g[f][i][j]);
        [numerator.x, numerator.y, numerator.z, form.w[j]]
    }).collect();
    let knots = [vec![0.; count], vec![1.; count]].concat();
    let curve = CurveEval::new(&Curve::RationalSpline { knots, homogeneous: homogeneous.clone() })?;
    print!("section-{order}-{name}\t{weight:.17e}\t{count}");
    for [x, y, z, w] in homogeneous {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", w / form.w[0], x / w, y / w, z / w);
    }
    for t in [0., 0.13, 0.43, 0.81, 1.] {
        let (point, tangent) = curve.derivs(t).ok_or("Missing rational section jet")?;
        print!("\t{t:.17e}");
        print_vector(point);
        print_vector(tangent);
    }
    println!();
    Ok(())
}

fn planar(k: &Kernel, order: usize, name: &str, wedge: f64, mode: &str, thumbweight: f64)
    -> Result<(), Box<dyn Error>>
{
    let radius = 1.5;
    let length = 4.;
    let width = 16.;
    let direction = if name == "square" {
        Vec3::Z
    } else {
        Vec3::new(0.5, 0., 3.0_f64.sqrt() / 2.)
    };
    let axial = Vec3::Y * length;
    let offset = radius / (wedge * 0.5).tan();
    let center = Point3::new(offset, 0., radius);
    let first = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::ZERO, Vec3::X * width, axial, Vec3::X * width + axial,
    )?);
    let second = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::ZERO, axial, direction * width, axial + direction * width,
    )?);
    let leader = BSplineCurve::create_line_segment(3, center, center + axial)?;
    let first_seed = BSplineCurve::create_line_segment(3, Point3::new(offset / width, 0., 0.),
        Point3::new(offset / width, 1., 0.))?;
    let second_seed = BSplineCurve::create_line_segment(3, Point3::new(0., offset / width, 0.),
        Point3::new(1., offset / width, 0.))?;
    let support = [&first, &second];
    let input = BlendDefinitionInput {
        supports: support, sides: [1., 1.], offsets: [radius, radius], law: None,
        order: order as u32, thumbweight, leader: &leader, seeds: [&first_seed, &second_seed],
        bound: 0.001, chamfer: None,
    };
    let first_rail = Point3::new(offset, 0., 0.);
    let second_rail = direction * offset;
    let form = BSplineSurface::create_bilinear_surface(first_rail, first_rail + axial,
        second_rail, second_rail + axial)?;
    let blend = ProceduralBlend::create(k, &form, &input, |n, w| GnSectionFsg::is_valid(n as usize, w))?;
    let generator = GnSectionFsg::new(order, thumbweight);
    let seed = [offset / width, 0.5, 0.5, offset / width];
    let feet = [first_rail + axial * 0.5, second_rail + axial * 0.5];
    let n0 = generator.contact_order_at(k, support, &leader, 0.5, seed, feet, 0)?;
    let n1 = generator.contact_order_at(k, support, &leader, 0.5, seed, feet, 1)?;
    let resolved = if thumbweight == GN_THUMBWEIGHT_EQUAL_AREA {
        GnSectionFsg::equal_area_thumbweight(order, wedge)?
    } else { thumbweight };
    print!("planar-{order}-{name}-{mode}\t{wedge:.17e}\t{resolved:.17e}\t{n0}\t{n1}");
    for (s, t) in [(0., 0.), (0.25, 0.19), (0.5, 0.5), (0.8, 0.78), (1., 1.)] {
        let jet = blend.evaluate_definition(k, s, t, 1, 1)?;
        print!("\t{s:.17e}\t{t:.17e}");
        for value in [jet[0][0], jet[1][0], jet[0][1]] {
            print_vector(value);
        }
    }
    println!();
    Ok(())
}

fn print_vector(v: Vec3) {
    print!("\t{:.17e}\t{:.17e}\t{:.17e}", v.x, v.y, v.z);
}

fn moving_definition(k: &Kernel, order: usize, name: &str, cylinder: bool, mode: &str, thumbweight: f64)
    -> Result<(), Box<dyn Error>>
{
    let radius = 0.4;
    let knot = name == "knot";
    let (rows, degree_v, knots_u, knots_v) = if cylinder {
        let rows = [(2., 0., 1.), (2., 2., std::f64::consts::FRAC_1_SQRT_2), (0., 2., 1.)]
            .into_iter().map(|(x, z, w)| vec![CPoint::new(x * w, 0., z * w, w), CPoint::new(x * w, 4. * w, z * w, w)]).collect();
        (rows, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 4., 4.])
    } else if knot {
        let rows = [(0., 0.), (0.5, 0.), (1., 0.25), (1.5, 0.5), (2., 1.35)]
            .into_iter().map(|(x, z)| vec![CPoint::new(x, 0., z, NOW), CPoint::new(x, 4., z, NOW)]).collect();
        (rows, 1, vec![0., 0., 0., 1., 1., 2., 2., 2.], vec![0., 0., 4., 4.])
    } else {
        let rows = (0..=2).map(|i| (0..=2).map(|j| {
            let x = f64::from(i);
            let y = 2. * f64::from(j);
            let z = if i == 2 { 0.8 } else { 0. } + 0.035 * x * y + if j == 2 { 0.16 } else { 0. };
            CPoint::new(x, y, z, NOW)
        }).collect()).collect();
        (rows, 2, vec![0., 0., 0., 2., 2., 2.], vec![0., 0., 0., 4., 4., 4.])
    };
    let first = Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 2, degree_v, knots_u, knots_v)?, false));
    let center_x = 1. - radius * 0.5 / 1.25_f64.sqrt();
    let center_z = 0.25 + radius / 1.25_f64.sqrt();
    let tilt = 0.12;
    let wall = if knot { center_x - 2. * tilt - radius * 1.0_f64.hypot(tilt) } else { 0.35 };
    let rows = [0., 4.].into_iter().map(|y| {
        let x = wall + tilt * y;
        vec![CPoint::new(x, y, -1., NOW), CPoint::new(x, y, 4., NOW)]
    }).collect();
    let second = Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 1, 1,
        vec![0., 0., 4., 4.], vec![-1., -1., 4., 4.])?, false));
    let (z0, z1, z2) = if cylinder { (1.45, 1.35, 1.07) } else { (0.62, 0.75, 0.84) };
    let leader = if knot {
        BSplineCurve::create_line_segment(3, Point3::new(center_x, 0.4, center_z), Point3::new(center_x, 3.6, center_z))?
    } else {
        BSplineCurve::from_nurb(NurbCurve::new(vec![
            CPoint::new(0.75, 0.4, z0, NOW),
            CPoint::new(1.1, 2.1, z1, NOW),
            CPoint::new(1.18, 3.5, z2, NOW),
        ], 2, vec![0., 0., 0., 1., 1., 1.])?, 3, false)
    };
    let (u0, u1, y1) = if knot { (0.8, 1.2, 3.6) } else if cylinder { (0.66, 0.52, 3.5) } else { (0.95, 1.3, 3.5) };
    let seed0 = BSplineCurve::create_line_segment(3, Point3::new(u0, 0.4, 0.), Point3::new(u1, y1, 0.))?;
    let seed1 = if knot {
        BSplineCurve::create_line_segment(3, Point3::new(0.45, 0.65, 0.), Point3::new(3.65, 0.65, 0.))?
    } else {
        BSplineCurve::create_line_segment(3, Point3::new(0.45, z0, 0.), Point3::new(3.55, z2, 0.))?
    };
    let form = BSplineSurface::create_bilinear_surface(Point3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y)?;
    let law = match mode {
        "law" => Some(BSplineCurve::from_nurb(NurbCurve::new(vec![
            CPoint::new(0.32, 0., 0., 1.),
            CPoint::new(0.53 * 0.8, 0., 0., 0.8),
            CPoint::new(0.43, 0., 0., 1.),
        ], 2, vec![0., 0., 0., 1., 1., 1.])?, 3, false)),
        "law-knot" => Some(BSplineCurve::from_nurb(NurbCurve::new(vec![
            CPoint::new(0.32, 0., 0., NOW),
            CPoint::new(0.53, 0., 0., NOW),
            CPoint::new(0.43, 0., 0., NOW),
        ], 1, vec![0., 0., 0.5, 1., 1.])?, 3, false)),
        _ => None,
    };
    let chamfer = chamfer_sizes(mode, knot)?;
    let offsets = chamfer.map_or(Ok([radius, radius]), |sizes| sizes.offsets())?;
    let input = BlendDefinitionInput {
        supports: [&first, &second], sides: [1., 1.], offsets, law: law.as_ref(),
        order: order as u32, thumbweight, leader: &leader, seeds: [&seed0, &seed1],
        bound: 0.001, chamfer,
    };
    let blend = ProceduralBlend::create(k, &form, &input, |n, w| GnSectionFsg::is_valid(n as usize, w))?;
    print!("definition-{order}-{name}-{mode}");
    let ordinary = [(0., 0.3, false), (0.18, 0., false), (0.42, 0.41, false), (0.69, 1., false), (1., 0.71, false)];
    let crossing = [(0.5, 0.5, true), (0.5, 0.5, false)];
    for &(s, t, before) in if knot || mode == "law-knot" { &crossing[..] } else { &ordinary[..] } {
        let jet = blend.evaluate_definition_sided(k, s, t, 1, 1, before)
            .map_err(|error| format!("{name} {mode} order {order} at ({s}, {t}): {error}"))?;
        print!("\t{s:.17e}\t{t:.17e}");
        for value in [jet[0][0], jet[1][0], jet[0][1]] {
            print_vector(value);
        }
    }
    println!();
    let record_case = match (order, name, mode) {
        (0, "graph", "angle") | (1, "graph", "law-knot") | (1, "cylinder", "law") |
        (2..=4, "graph", "equal-area") | (4, "cylinder", "fixed") => true,
        _ => false,
    };
    if record_case {
        replay_mapped_record(k, &blend, &format!("record-{order}-{name}-{mode}"))?;
    }
    Ok(())
}

fn replay_mapped_record(k: &Kernel, blend: &ProceduralBlend, name: &str) -> Result<(), Box<dyn Error>> {
    let mut record = to_record(k, blend)?;
    record.definition.bound = 16.0;
    record.definition.map.a = [0.75, 0.875];
    record.definition.map.b = [-0.5, -0.75];
    record.definition.map.swapped = true;
    let loaded = from_record(k, &record)?;
    if record != to_record(k, &loaded)? {
        return Err(format!("{name}: native to_record did not preserve the definition and form").into());
    }
    print!("{name}");
    for (u, v, right) in [(0.0, 0.0, true), (0.3, 0.5, true), (0.3, 0.5, false), (0.81, 1.0, false), (1.0, 0.68, true)] {
        let flags = EvaluateFlags {
            v_side: if right { Side::Left } else { Side::Right },
            non_zero_tangents: false,
            ..EvaluateFlags::default()
        };
        let uv = Point2::new(u, v);
        let jet = loaded.evaluate_simple(k, uv, 1, 1, flags)?;
        print!("\t{u:.17e}\t{v:.17e}\t{}", u8::from(right));
        for value in [jet[0][0], jet[1][0], jet[0][1], loaded.net().evaluate_point(uv)?] {
            print_vector(value);
        }
    }
    println!();
    Ok(())
}

fn observe_station(k: &Kernel, name: &str, order: usize, side: i32, extended: bool, square: bool)
    -> Result<(), Box<dyn Error>>
{
    let radius = 0.4;
    let height = if square { 0. } else { 0.25 };
    let slope = 2. * height;
    let norm = 1.0_f64.hypot(slope);
    let cylinder = name == "rational-cylinder";
    let center = if cylinder {
        let x = (2. - radius) * std::f64::consts::FRAC_1_SQRT_2;
        Point3::new(x, 0., x)
    } else {
        Point3::new(1. - radius * slope / norm, 0., height + radius / norm)
    };
    let wall = center.x - radius;
    let ymax = if extended { 1. } else { 4. };
    let (profile, knots) = if side == 0 {
        (vec![(0., 0.), (1., 0.), (2., 4. * height)], vec![0., 0., 0., 2., 2., 2.])
    } else {
        (vec![(0., 0.), (0.5, 0.), (1., 0.25), (1.5, 0.5), (2., 1.35)],
            vec![0., 0., 0., 1., 1., 2., 2., 2.])
    };
    let (rows, knots) = if cylinder {
        let rows = [(2., 0., 1.), (2., 2., std::f64::consts::FRAC_1_SQRT_2), (0., 2., 1.)]
            .into_iter().map(|(x, z, w)| vec![CPoint::new(x * w, 0., z * w, w), CPoint::new(x * w, ymax * w, z * w, w)]).collect();
        (rows, vec![0., 0., 0., 1., 1., 1.])
    } else {
        (profile.into_iter().map(|(x, z)| vec![CPoint::new(x, 0., z, NOW), CPoint::new(x, ymax, z, NOW)]).collect(), knots)
    };
    let first = Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 2, 1,
        knots, vec![0., 0., ymax, ymax])?, false));
    let rows = [0., 4.].into_iter().map(|y| vec![CPoint::new(wall, y, -1., NOW), CPoint::new(wall, y, 4., NOW)]).collect();
    let second = Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 1, 1,
        vec![0., 0., 4., 4.], vec![-1., -1., 4., 4.])?, false));
    let guide = center + Vec3::new(0.11, 0., -0.07);
    let leader = BSplineCurve::create_line_segment(3, guide, guide + Vec3::new(0., 4., 0.))?;
    let s = 0.43;
    let y = 4. * s;
    let first_seed = if cylinder { 0.41 } else if side == 0 { 0.91 } else { 1. };
    let options = StationOptions { law: None, top: order, sides: Some([side, 0, 0, 0]), before: false };
    let (station, curves) = gn_solve_station_with(k, [&first, &second], &leader, s,
        [first_seed, y - 0.13, y + 0.19, center.z + 0.08],
        [radius, radius], [1., 1.], Trunc::new(0, order)?, 1e-9, options).0?;
    let at = |series: &solidcore::blend::fillet_section::series::VSer<f64>, e| {
        Vec3::new(series.a[0].at(0, e), series.a[1].at(0, e), series.a[2].at(0, e))
    };
    let ball = at(&station.v, 0);
    let radii = station.f.each_ref().map(|rail| at(rail, 0) - ball);
    let weight = GnSectionFsg::new(order, GN_THUMBWEIGHT_EQUAL_AREA).thumbweight_at(k, radii[0].dot(radii[1]) / (radius * radius))?;
    print!("station-{name}-{order}\t{weight:.17e}");
    print_vector(ball);
    for i in 0..2 {
        print!("\t{:.17e}\t{:.17e}", station.x[2 * i].at(0, 0), station.x[2 * i + 1].at(0, 0));
        print_vector(at(&station.f[i], 0));
        print_vector(at(&curves.n[i], 0));
        let factorials = [1., 2., 6., 24.];
        for e in 1..=order {
            print_vector(at(&station.f[i], e) * factorials[e - 1]);
        }
    }
    let form = gn_form(order, weight);
    let count = form.w.len();
    let homogeneous: Vec<[f64; 4]> = (0..count).map(|j| {
        let numerator = (0..2).flat_map(|f| (0..=order).map(move |e| (f, e)))
            .fold(Vec3::ZERO, |sum, (f, e)| sum + at(&station.f[f], e) * form.g[f][e][j]);
        [numerator.x, numerator.y, numerator.z, form.w[j]]
    }).collect();
    let knots = [vec![0.; count], vec![1.; count]].concat();
    let section = CurveEval::new(&Curve::RationalSpline { knots, homogeneous })?;
    for t in [0., 0.27, 0.61, 1.] {
        let (point, tangent) = section.derivs(t).ok_or("Missing curved station section jet")?;
        print!("\t{t:.17e}");
        print_vector(point);
        print_vector(tangent);
    }
    println!();
    Ok(())
}
