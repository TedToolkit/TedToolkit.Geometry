// Replays the offset enclosures from solidcore/src/blend/fillet_section/offset_box.rs.
use solidcore::{
    Vec3,
    blend::fillet_section::{
        interval::Ivl,
        offset_box::{offset_crossed_knot_jumps, offset_partials_over_piece},
        series::V3,
        station::Nurbs,
    },
    nurbs::{
        b_spline_surface::BSplineSurface,
        math::{CPoint, NOW},
        srf_basic::Surface as NlSurface,
    },
};
use std::error::Error;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

pub fn run() -> Result<()> {
    let parabola = net(
        2, vec![0., 0., 0., 1., 1., 1.],
        [(0., 0.), (0.5, 0.), (1., 0.5)].into_iter()
            .map(|(x, z)| vec![CPoint::new(x, 0., z, NOW), CPoint::new(x, 1., z, NOW)])
            .collect(),
    )?;
    let jet = offset_partials_over_piece(&parabola, Ivl::from(0.4), 2, 1, 0.5, 0.5, 0.25, 0.25, 2)?;
    print!("curved-partials");
    for (u, v) in [(0, 0), (1, 0), (0, 1), (2, 0), (1, 1), (0, 2)] {
        print_intervals(jet.at(u, v));
    }
    println!();

    let w = std::f64::consts::FRAC_1_SQRT_2;
    let arc = net(
        2, vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.],
        [(1., 0., 1.), (1., 1., w), (0., 1., 1.), (-1., 1., w), (-1., 0., 1.)].into_iter()
            .map(|(x, y, w)| vec![CPoint::new(x * w, y * w, 0., w), CPoint::new(x * w, y * w, w, w)])
            .collect(),
    )?;
    let arc_uv = [(0.45, 0.5, 2), (0.5, 0.55, 4)];
    let transverse = [(0.25, 0.25, 1)];
    println_jump("arc-jump", offset_crossed_knot_jumps(&arc, Ivl::from(0.5), &arc_uv, &transverse, true, true)?);
    println_jump("arc-narrow-jump", offset_crossed_knot_jumps(&arc, Ivl::from(0.5), &arc_uv,
        &[(0.25, 0.25 + 1e-8, 1)], true, true)?);

    let crease = net(
        1, vec![0., 0., 0.5, 1., 1.],
        [(0., 0.), (0.5, 0.5), (1., 0.)].into_iter()
            .map(|(x, z)| vec![CPoint::new(x, 0., z, NOW), CPoint::new(x, 1., z, NOW)])
            .collect(),
    )?;
    let crease_uv = [(0.4, 0.5, 1), (0.5, 0.6, 2)];
    println_jump("crease-jump", offset_crossed_knot_jumps(&crease, Ivl::from(1.), &crease_uv, &transverse, true, true)?);
    println!("nonmonotone\t{}", u8::from(offset_crossed_knot_jumps(
        &crease, Ivl::from(1.), &crease_uv, &transverse, false, true)?.is_none()));
    println_jump("zero-offset", offset_crossed_knot_jumps(&crease, Ivl::from(0.), &crease_uv, &transverse, false, true)?);
    Ok(())
}

fn net(degree: usize, knots: Vec<f64>, rows: Vec<Vec<CPoint>>) -> Result<Nurbs> {
    let raw = NlSurface::new(rows, degree, 1, knots, vec![0., 0., 1., 1.])?;
    Ok(Nurbs::of(&BSplineSurface::from_nurb(raw, false))?)
}

fn println_jump(name: &str, jump: Option<V3<Ivl>>) {
    print!("{name}");
    print_intervals(jump.expect("expected a finite knot jump enclosure"));
    println!();
}

fn print_intervals(value: V3<Ivl>) {
    for component in [value.x, value.y, value.z] {
        print!("\t{:.17e}\t{:.17e}", component.lo, component.hi);
    }
}

pub fn run_analytic() -> Result<()> {
    use solidcore::{
        Kernel, Point2, Point3,
        curve::{hyperbola::Hyperbola, line::Line, parabola::Parabola},
        eval::{Curve, CurveEval, Frame},
        geom::{axis2_placement::Axis2Placement, extent1d::Extent1d},
        surface::{
            cone::Cone, offset_surface::{OffsetSurface, SS_UNKNOWN}, sphere::Sphere,
            surface::Surface, torus::{Torus, TorusOptions},
        },
    };
    let k = Kernel::default();
    let axes = Axis2Placement::IDENTITY;
    let cylinder = Surface::from(Cone::create_canonical_cylinder(&k, &axes, 2.)?);
    let cone = Surface::from(Cone::create_canonical(&k, &axes, 1.25, 2.45, 3., false, false)?);
    let sphere = Surface::from(Sphere::create_canonical(&k, &axes, 2.5)?);
    let torus = Surface::from(Torus::create_canonical(&k, &axes, 3., 0.7, TorusOptions::default(), None)?);
    for (name, base, distance, angular_v, phase) in [
        ("cylinder", cylinder, 0.2, false, 0.),
        ("cone", cone, 0.2, false, 0.),
        ("sphere", sphere, 0.2, true, 0.),
        ("torus", torus, -0.15, true, 0.31),
    ] {
        let offset = OffsetSurface::new(&k, distance, base.clone(), true, SS_UNKNOWN)?;
        let point = |t: f64| -> Result<Vec3> {
            let u = 0.4 + 0.7 * t;
            let v = 0.55 - 0.22 * t + phase;
            let step = Point2::new(u.to_degrees(), if angular_v { v.to_degrees() } else { v });
            Ok(offset.evaluate_point(&k, base.convert_uv_from_step_to_nurbs(&k, step)?)?)
        };
        sample_row(name, 0.37, point)?;
    }

    let frame = Frame { origin: [0., 0., 0.], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    let circle = CurveEval::new(&Curve::Circle { frame: frame.clone(), radius: 2.4 })?;
    let ellipse = CurveEval::new(&Curve::Ellipse { frame, radii: [2.2, 1.1] })?;
    for (name, curve, parameter, start, rate) in [
        ("circle", &circle, 0.42, 0., 1.),
        ("circular-arc", &circle, 0.42, 0., 1.),
        ("ellipse", &ellipse, 0.42, 0., 1.),
        ("elliptical-arc", &ellipse, 0.37, 0.6, -1.1),
    ] {
        let angle = start + rate * parameter;
        let (point, derivative) = curve.derivs(angle).ok_or("undefined angular conic")?;
        row(name, parameter, &[point, derivative * rate, point * (-rate * rate)]);
    }
    let t = 0.4;
    let parabola = Parabola::create_canonical(&axes, 0.75);
    row("parabola", t, &parabola.evaluate_step(t, 2)?);
    let hyperbola = Hyperbola::new(Point3::ZERO, Vec3::X, Vec3::Y, Extent1d::from_min_max(-0.6, 0.9), 1.3, 0.65, 3);
    row("hyperbola", t, &hyperbola.evaluate_step(t, 2)?);
    for (name, z) in [("uv-line", 0.), ("spatial-line", 0.25)] {
        let line = Line::create_canonical(Point3::new(1.5, -1., z), Vec3::new(-0.5, 2., 0.));
        row(name, -0.75, &line.evaluate_step(-0.75, 2));
    }

    Ok(())
}

pub fn run_swept() -> Result<()> {
    use solidcore::{
        Kernel, Point2,
        curve::curve::Curve,
        eval::{EvalCurve, EvalSurface},
        nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as NlCurve},
        surface::surf_of_extrusion::SurfOfExtrusion,
    };
    let k = Kernel::default();
    let controls = [[1.25, 0., 0., 1.], [1.55, 0., 0.4, 1.], [1.85, 0., 1.2, 1.]];
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let raw = NlCurve::new(controls.iter().map(|p| CPoint::new(p[0], p[1], p[2], NOW)).collect(), 2, knots.clone())?;
    let extrusion = SurfOfExtrusion::create_canonical(
        &k,
        Curve::from(BSplineCurve::from_nurb(raw, 3, false)),
        Vec3::new(0.2, 1.6, -0.25),
    )?;
    sample_row("extrusion", 0.37, |t| {
        let [u, v] = swept_parameters(t);
        let d = extrusion.evaluate_step(&k, Point2::new(u, v), 1, 1)?;
        Ok(d[0] + 0.17 * d[2].cross(d[1]).unitize()?)
    })?;

    let placement = [[-1.2, 0.25, 0.2, 3.], [0.1, 0.8, -0.1, -2.], [0., 0.2, 1.1, 5.]];
    let open = EvalCurve::new(2, knots, controls.to_vec());
    let closed = EvalCurve::new(3, vec![0., 0., 0., 0., 1., 1., 1., 1.],
        vec![[2., 0., 0., 1.], [3., 0., 1., 1.], [4., 0., -0.65, 1.], [2., 0., 0., 1.]]);
    for (name, profile, swap, shift) in [
        ("revolution-profile-first", &open, false, 0.),
        ("revolution-angle-first", &open, true, 0.),
        ("revolution-wrapped", &closed, true, 1.),
    ] {
        let basis = EvalSurface::Revolved {
            profile: profile.clone(),
            origin: Vec3::new(0.25, 0., 0.4),
            axis: Vec3::Z,
            transform: placement,
            swap,
        };
        sample_row(name, 0.37, |t| {
            let [profile, angle] = swept_parameters(t);
            let (u, v) = if swap { (angle, profile + shift) } else { (profile + shift, angle) };
            let (p, du, dv) = basis.derivs(u, v).ok_or("undefined revolved basis")?;
            Ok(p + 0.17 * du.cross(dv).unitize()?)
        })?;
    }
    Ok(())
}

pub fn run_nested() -> Result<()> {
    use solidcore::{
        Kernel, Point2, geom::axis2_placement::Axis2Placement,
        surface::{cone::Cone, offset_surface::{OffsetSurface, SS_UNKNOWN}, surface::Surface},
    };
    use solidcore_step::{geom::{Logical, Surface as StepSurface}, p21, read::{Reader, Units}};
    use std::sync::Arc;

    let k = Kernel::default();
    let cylinder = Surface::from(Cone::create_canonical_cylinder(&k, &Axis2Placement::IDENTITY, 5.)?);
    let exchange = p21::parse(include_str!("../../Step/step_sweeps.stp"))?;
    let step_cylinder = Reader::new(&exchange, Units::default()).surface(25)?;
    let t = 0.37;
    for (key, step_key, inner, outer) in [
        ("regular-kernel", Some("regular-step"), 0.4, 0.15),
        ("inverted-kernel", Some("inverted-step"), -6., 0.5),
        ("collapsed-kernel", None, -5., 0.5),
    ] {
        let inner_offset = Surface::from(OffsetSurface::new(&k, inner, cylinder.clone(), true, SS_UNKNOWN)?);
        let nested = OffsetSurface::new(&k, outer, inner_offset, true, SS_UNKNOWN)?;
        sample_row(key, t, |parameter| {
            let [u, v] = nested_parameters(parameter);
            Ok(nested.evaluate_point(&k, cylinder.convert_uv_from_step_to_nurbs(&k, Point2::new(u.to_degrees(), v))?)?)
        })?;
        if let Some(step_key) = step_key {
            let inner_offset = Arc::new(StepSurface::Offset {
                basis: step_cylinder.clone(), distance: inner, self_intersect: Logical::Unknown,
            });
            let nested = StepSurface::Offset {
                basis: inner_offset, distance: outer, self_intersect: Logical::Unknown,
            };
            let [u, v] = nested_parameters(t);
            let [x, y, z] = nested.point(u, v).ok_or("undefined nested STEP offset")?;
            row(step_key, t, &[Vec3::new(x, y, z)]);
        }
    }
    Ok(())
}

fn nested_parameters(t: f64) -> [f64; 2] {
    [0.31 + 0.6 * t, 0.4 + 0.25 * t]
}

pub fn run_extended() -> Result<()> {
    use solidcore::{
        Kernel, Point2,
        geom::extent2d::{SS_NONE, SS_VMIN},
        surface::{offset_surface::OffsetSurface, surface::Surface},
    };
    let mut kernel = Kernel::default();
    kernel.fixes.offset_extension_from_base = false;
    kernel.fixes.offset_extension_as_itself = false;

    let mut clamped = OffsetSurface::new(&kernel, 0.2, spline_basis(false)?, true, SS_NONE)?;
    visit("clamped", &kernel, &mut clamped, Point2::new(1.25, 0.3))?;
    let mut legacy = OffsetSurface::new(&kernel, 0.2, spline_basis(false)?, true, SS_NONE)?;
    legacy.set_allow_extension(true);
    visit("legacy-first", &kernel, &mut legacy, Point2::new(1.25, 0.3))?;
    visit("legacy-second", &kernel, &mut legacy, Point2::new(-0.2, 1.4))?;

    kernel.fixes.offset_extension_from_base = true;
    let mut fixed = OffsetSurface::new(&kernel, 0.2, spline_basis(true)?, true, SS_NONE)?;
    fixed.set_allow_extension(true);
    visit("fixed-first", &kernel, &mut fixed, Point2::new(1.25, 0.3))?;
    visit("fixed-second", &kernel, &mut fixed, Point2::new(3.1, 0.3))?;
    visit("fixed-inside", &kernel, &mut fixed, Point2::new(0.7, 0.4))?;
    let mut reordered = OffsetSurface::new(&kernel, 0.2, spline_basis(true)?, true, SS_NONE)?;
    reordered.set_allow_extension(true);
    visit("fixed-reordered", &kernel, &mut reordered, Point2::new(3.1, 0.3))?;

    let h = std::f64::consts::FRAC_1_SQRT_2;
    let ring = [
        (1., 0., 1.), (1., 1., h), (0., 1., 1.), (-1., 1., h), (-1., 0., 1.),
        (-1., -1., h), (0., -1., 1.), (1., -1., h), (1., 0., 1.),
    ];
    let raw = NlSurface::new(
        ring.into_iter().map(|(x, y, w)| vec![CPoint::new(x * w, y * w, 0., w), CPoint::new(x * w, y * w, w, w)]).collect(),
        2, 1, vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.], vec![0., 0., 1., 1.],
    )?;
    let cylinder = Surface::from(BSplineSurface::from_nurb(raw, false));
    let mut periodic = OffsetSurface::new(&kernel, 0.2, cylinder, true, SS_VMIN)?;
    periodic.set_allow_extension(true);
    visit("periodic-clamped", &kernel, &mut periodic, Point2::new(1.2, -0.4))?;
    visit("periodic-extended", &kernel, &mut periodic, Point2::new(1.2, 1.25))?;
    fn spline_basis(rational: bool) -> Result<Surface> {
        let rows = [(0., 0.), (0.5, 0.), (1., 0.5)].into_iter().enumerate()
            .map(|(i, (x, z))| [0., 1.].into_iter().enumerate()
                .map(|(j, y)| {
                    let w = if rational { 0.8 + 0.1 * i as f64 + 0.15 * j as f64 } else { 1. };
                    CPoint::new(x * w, y * w, (z + 0.3 * x * y) * w, if rational { w } else { NOW })
                }).collect())
            .collect();
        let raw = NlSurface::new(rows, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?;
        Ok(Surface::from(BSplineSurface::from_nurb(raw, false)))
    }

    fn visit(key: &str, kernel: &Kernel, offset: &mut OffsetSurface, uv: Point2) -> Result<()> {
        let p = offset.evaluate_point_extending(kernel, uv)?;
        let stored = offset.extended_base_surface();
        let bounds = match stored {
            Some(surface) => surface.natural_uv_domain_with_nurb(kernel)?,
            None => offset.natural_uv_domain_with_nurb(kernel)?,
        };
        print!("{key}");
        for value in [uv.x, uv.y, p.x, p.y, p.z, f64::from(stored.is_some()),
            bounds.min().x, bounds.max().x, bounds.min().y, bounds.max().y] {
            print!("\t{value:.17e}");
        }
        println!();
        Ok(())
    }
    Ok(())
}

pub fn run_analytic_extension() -> Result<()> {
    use solidcore::{
        Kernel, Point2,
        curve::curve::Curve,
        geom::extent2d::{Extent2d, SS_NONE},
        nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as NlCurve},
        surface::{
            cone::Cone, offset_surface::OffsetSurface, sphere::{Sphere, SphereOptions},
            surf_of_revolution::SurfOfRevolution, surface::Surface, torus::{Torus, TorusOptions},
        },
    };
    let mut kernel = Kernel::default();
    kernel.fixes.offset_extension_from_base = true;
    kernel.fixes.offset_extension_as_itself = true;
    let cylinder = |angle| -> Result<Surface> {
        let mut basis = Cone::new_cylinder_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 5., 0., angle, 10., false, false, false);
        basis.make_nurb(&kernel)?;
        Ok(Surface::from(basis))
    };
    let mut cone = Cone::new_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 5., 7.5, 0., 153., 10., false, false, false);
    cone.make_nurb(&kernel)?;
    let sphere = Sphere::new(&kernel, Vec3::ZERO, Vec3::X, Vec3::Y, Extent2d::from_bounds(0., -30., 120., 40.),
        5., SphereOptions::default())?;
    let torus = Torus::new(&kernel, Vec3::ZERO, Vec3::X, Vec3::Y, Extent2d::from_bounds(0., -60., 200., 60.),
        10., 3., TorusOptions::default())?;
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let profile = NlCurve::new([(10., -2., 1.), (12., -2., h), (12., 0., 1.), (12., 2., h), (10., 2., 1.)]
        .into_iter().map(|(x, z, w)| CPoint::new(x * w, 0., z * w, w)).collect(), 2,
        vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.])?;
    let mut revolution = SurfOfRevolution::new(&kernel, Curve::from(BSplineCurve::from_nurb(profile, 3, false)),
        Vec3::ZERO, Vec3::X, Vec3::Y, Extent2d::from_bounds(0., 0., 90., 1.), false)?;
    revolution.make_nurb(&kernel)?;
    let cylinder_294 = [
        ("cylinder-before", 0.37, 0.43), ("cylinder-close", 1.027, 0.43),
        ("cylinder-wrap", 1.027 + 3. * 360. / 294., 0.43), ("cylinder-after", 0.37, 0.43),
    ];
    let cylinder_60 = [("cylinder-small-open", 1.1, 0.35), ("cylinder-small-closed", -7.8, 0.35)];
    let cone = (Surface::from(cone), [("cone-low", 0.41, -0.24), ("cone-corner", 1.31, 1.35)]);
    let sphere = (Surface::from(sphere), [("sphere-v", 0.38, 1.32), ("sphere-corner", -0.22, -0.35)]);
    let torus = (Surface::from(torus), [("torus-v", 0.42, 1.33), ("torus-corner", 1.37, -0.28)]);
    let revolution = (Surface::from(revolution), [("profile-circle-v", 0.31, 1.29), ("profile-circle-corner", 1.29, -0.27)]);
    for (basis, distance, queries) in [
        (cylinder(294.)?, 4., cylinder_294.as_slice()), (cylinder(60.)?, 4., cylinder_60.as_slice()),
        (cone.0, 0.9, cone.1.as_slice()), (sphere.0, 2., sphere.1.as_slice()),
        (torus.0, 1., torus.1.as_slice()), (revolution.0, 0.5, revolution.1.as_slice()),
    ] {
        let domain = basis.natural_uv_domain_with_nurb(&kernel)?;
        let min = domain.min();
        let size = domain.size();
        let mut offset = OffsetSurface::new(&kernel, distance, basis, true, SS_NONE)?;
        offset.set_allow_extension(true);
        for &(key, u, v) in queries {
            let uv = Point2::new(min.x + u * size.x, min.y + v * size.y);
            let p = offset.evaluate_point_extending(&kernel, uv)?;
            let extended = offset.extended_base_surface();
            let active = match extended {
                Some(extended) => extended.natural_uv_domain_with_nurb(&kernel)?,
                None => domain,
            };
            print!("{key}");
            for value in [u, v, p.x, p.y, p.z, f64::from(extended.is_some()),
                (active.min().x - min.x) / size.x, (active.max().x - min.x) / size.x,
                (active.min().y - min.y) / size.y, (active.max().y - min.y) / size.y] {
                print!("\t{value:.17e}");
            }
            println!();
        }
    }
    Ok(())
}

pub fn run_analytic_round_stations() -> Result<()> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| analytic_round_stations().map_err(|error| error.to_string()))?
        .join().map_err(|_| "analytic round station worker panicked")??;
    Ok(())
}

fn analytic_round_stations() -> Result<()> {
    use solidcore::{
        Kernel, Point2,
        blend::fillet_section::{series::{Trunc, VSer}, station::{StationOptions, gn_solve_station_with}},
        geom::extent2d::SS_NONE,
        nurbs::b_spline_curve::BSplineCurve,
        surface::{cone::Cone, offset_surface::OffsetSurface, surface::Surface},
    };
    let mut k = Kernel::default();
    k.fixes.offset_extension_from_base = true;
    k.fixes.offset_extension_as_itself = true;
    for (key, sweep, root, seed, s, order) in [
        ("cross-source-boundary", 60., 1.24, 0.93, 0.37, 2),
        ("wrap-closed-turn", 294., 1.055, 1.031 + 3. * 360. / 294., 0.61, 4),
    ] {
        let mut cylinder = Cone::new_cylinder_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 5., 0., sweep, 10., false, false, false);
        cylinder.make_nurb(&k)?;
        let cylinder = Surface::from(cylinder);
        let domain = cylinder.natural_uv_domain_with_nurb(&k)?;
        let u = |t: f64| domain.min().x + t * domain.size().x;
        let radius = 0.6;
        let z = 10. * s;
        let mut offset = OffsetSurface::new(&k, radius, cylinder, true, SS_NONE)?;
        offset.set_allow_extension(true);
        let center = offset.evaluate_point_extending(&k, Point2::new(u(root), z))?;
        let first = offset.extended_base_surface().ok_or("the circular support was not continued")?;
        let active = first.natural_uv_domain_with_nurb(&k)?;
        let canonical_seed = active.u_interval().periodic_wrap(u(seed));
        let wall = center.x - radius;
        let rows = [-10., 10.].into_iter().map(|y| vec![CPoint::new(wall, y, 0., NOW), CPoint::new(wall, y, 10., NOW)]).collect();
        let second = Surface::from(BSplineSurface::from_nurb(NlSurface::new(rows, 1, 1,
            vec![-10., -10., 10., 10.], vec![0., 0., 10., 10.])?, false));
        let guide = Vec3::new(center.x + 0.1, center.y - 0.2, 0.);
        let leader = BSplineCurve::create_line_segment(3, guide, guide + 10. * Vec3::Z)?;
        let (station, curves) = gn_solve_station_with(&k, [first, &second], &leader, s,
            [canonical_seed, z - 0.17, center.y + 0.22, z + 0.12], [radius, radius], [1., 1.],
            Trunc::new(0, order)?, 1e-9, StationOptions { top: order, ..StationOptions::default() }).0?;
        print!("{key}");
        for parameter in [sweep, seed, s, order as f64, wall, center.y] {
            print!("\t{parameter:.17e}");
        }
        let at = |series: &VSer<f64>, e| Vec3::new(series.a[0].at(0, e), series.a[1].at(0, e), series.a[2].at(0, e));
        let emit = |v: Vec3| print!("\t{:.17e}\t{:.17e}\t{:.17e}", v.x, v.y, v.z);
        emit(at(&station.v, 0));
        for side in 0..2 {
            print!("\t{:.17e}\t{:.17e}", station.x[2 * side].at(0, 0), station.x[2 * side + 1].at(0, 0));
            emit(at(&station.f[side], 0));
            emit(at(&curves.n[side], 0));
            for e in 1..=order {
                emit(at(&station.f[side], e) * [1., 2., 6., 24.][e - 1]);
            }
        }
        println!();
    }
    Ok(())
}

fn swept_parameters(t: f64) -> [f64; 2] {
    [0.28 + 0.41 * t, 0.34 - 0.27 * t]
}

fn sample_row(name: &str, t: f64, point: impl Fn(f64) -> Result<Vec3>) -> Result<()> {
    let h = 1e-3;
    let p = point(t)?;
    let a = point(t - 2. * h)?;
    let b = point(t - h)?;
    let c = point(t + h)?;
    let d = point(t + 2. * h)?;
    let first = (a - 8. * b + 8. * c - d) * (1. / (12. * h));
    let second = (-a + 16. * b - 30. * p + 16. * c - d) * (1. / (12. * h * h));
    row(name, t, &[p, first, second]);
    Ok(())
}

fn row(name: &str, parameter: f64, derivatives: &[Vec3]) {
    print!("{name}\t{parameter:.17e}");
    for v in derivatives {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", v.x, v.y, v.z);
    }
    println!();
}
