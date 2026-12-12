use solidcore::{
    Kernel, Result,
    blend::fillet_section::section::{ArcSection, GN_THUMBWEIGHT_EQUAL_AREA, GnSectionFsg},
    error::SolidError,
    math::Vec3,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::{BSplineSurface, SurfParamType}, math::CPoint, srf_basic},
    surface::{
        extend::{Continuity, ExtendRefusal, Extended},
        procedural_blend::{BlendDefinitionInput, ProceduralBlend, chamfer::{ChamferDefinition, ChamferSize}},
        side::BoxSide,
        surface::{Surface, SurfaceKind},
    },
};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};

#[allow(dead_code)]
#[path = "high_order_rounds.rs"]
mod high_order_rounds;

const BOUND: f64 = 0.001;
const SHIFT: f64 = 0.00025;

fn main() -> Result<()> {
    run()
}

pub(crate) fn run() -> Result<()> {
    std::thread::Builder::new()
        .stack_size(32 * 1024 * 1024)
        .spawn(cases)
        .unwrap()
        .join()
        .unwrap()
}

fn cases() -> Result<()> {
    let kernel = Kernel::default();
    for (name, order, side, distance) in [
        ("round-high", 1, BoxSide::VMax, 1.),
        ("round-low", 1, BoxSide::VMin, 0.6),
        ("round-swapped-reversed", 1, BoxSide::UMin, 0.7),
        ("round-interior-knot", 1, BoxSide::VMax, 0.35),
        ("chamfer-high", 0, BoxSide::VMax, 1.2),
        ("tiny", 1, BoxSide::VMax, 1e-12),
        ("g2-fixed", 2, BoxSide::VMax, 0.16),
        ("g3-equal-area", 3, BoxSide::VMin, 0.1),
        ("g4-fixed", 4, BoxSide::VMax, 0.12),
        ("g2-weight-pole", 2, BoxSide::VMax, 0.2),
    ] {
        let pole = name == "g2-weight-pole";
        let mut source = blend(&kernel, order, name == "round-interior-knot", name == "g3-equal-area", pole, false)?;
        if name == "round-swapped-reversed" {
            source.reverse(&kernel, SurfParamType::V)?;
            source.swap_uv(&kernel)?;
        }
        let SurfaceKind::ProceduralBlend(blend) = source.kind() else { panic!("expected a blend") };
        let original_bound = blend.bound();
        let domain = source.natural_uv_domain_with_nurb(&kernel)?;
        let result = match source.extended_by_distance(&kernel, &domain, side, Continuity::Ruled, distance) {
            Err(SolidError::ExtendRefused { refusal: ExtendRefusal::WeightVanishes, .. }) if pole => {
                println!("{name}\t2");
                continue;
            },
            result => result?,
        };
        let Some(extended) = result else {
            assert_eq!(name, "tiny");
            println!("{name}\t0");
            continue;
        };
        if matches!(name, "g2-fixed" | "g3-equal-area") {
            report_face(&format!("face-{name}"), &extended.surface, side, &domain);
        }
        report(&kernel, name, original_bound, side, &domain, extended)?;
    }
    high_order_rounds::replay_varying_equal_area_round(|k, surface| {
        let SurfaceKind::ProceduralBlend(blend) = surface.kind() else { panic!("expected a blend") };
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let side = BoxSide::VMax;
        let result = surface.extended_by_distance(k, &domain, side, Continuity::Natural, 0.012)?
            .expect("could not extend the varying equal-area round");
        report_face("face-g2-varying-equal-area", &result.surface, side, &domain);
        report(k, "g2-varying-equal-area", blend.bound(), side, &domain, result)?;
        let cropped = Surface::from(blend.split_at(k, 0.6, SurfParamType::U)?.0);
        let domain = cropped.natural_uv_domain_with_nurb(k)?;
        let side = BoxSide::UMax;
        let result = cropped.extended_by_distance(k, &domain, side, Continuity::Natural, 0.12)?
            .expect("could not extend the cropped spline-supported blend");
        report(k, "spine-spline-support", blend.bound(), side, &domain, result)?;
        Ok(())
    }).expect("could not replay the varying equal-area round");
    spine_cases(&kernel)?;
    Ok(())
}

fn spine_cases(k: &Kernel) -> Result<()> {
    for (name, order, split, reverse, side, distance) in [
        ("spine-new-station", 1, false, false, BoxSide::UMax, 3.),
        ("spine-inside", 1, true, false, BoxSide::UMax, 3.),
        ("spine-across-station", 1, true, false, BoxSide::UMax, 8.),
        ("spine-reversed", 1, true, true, BoxSide::UMin, 8.),
        ("spine-chamfer", 0, false, false, BoxSide::UMax, 2.),
        ("spine-g3", 3, false, false, BoxSide::UMax, 2.),
        ("spine-beyond-support", 1, false, false, BoxSide::UMax, 15.),
    ] {
        let mut source = blend(k, order, false, false, false, true)?;
        if split {
            let SurfaceKind::ProceduralBlend(pb) = source.kind() else { panic!("expected a blend") };
            source = Surface::from(pb.split_at(k, 0.5, SurfParamType::U)?.0);
        }
        if reverse {
            source.reverse(k, SurfParamType::U)?;
        }
        let domain = source.natural_uv_domain_with_nurb(k)?;
        let SurfaceKind::ProceduralBlend(pb) = source.kind() else { panic!("expected a blend") };
        let original_bound = pb.bound();
        let extended = match source.extended_by_distance(k, &domain, side, Continuity::Tangent, distance) {
            Err(SolidError::ExtendRefused { distance: Some(workable), .. }) if name == "spine-beyond-support" => {
                let retried = source.extended_by_distance(k, &domain, side, Continuity::Tangent, workable)?
                    .expect("the named distance must work");
                println!("{name}\t2\t{workable:.17e}\t{:.17e}\t{:.17e}", retried.across.enclosure.lower,
                    retried.across.enclosure.upper);
                continue;
            }
            result => result?.expect("could not grow the spine"),
        };
        if name == "spine-new-station" {
            report_face("face-spine-new-station", &extended.surface, side, &domain);
        }
        report(k, name, original_bound, side, &domain, extended)?;
    }
    Ok(())
}

fn report_face(name: &str, surface: &Surface, side: BoxSide, source: &solidcore::geom::extent2d::Extent2d) {
    use solidcore::topology::brep::sheet::sheet_on;
    use solidcore_convert::brep::{to_kernel_body, to_record};
    use solidcore_record::brep::{Surface as SurfaceRecord, blend::BlendDefinition};

    let mut k = Kernel::default();
    let outer = surface.natural_uv_domain_with_nurb(&k).expect("missing extended rectangle");
    let (mut sheet, _) = sheet_on(&mut k, surface.clone(), 1e-7).expect("could not make an extended sheet");
    let (record, _) = to_record(&mut k, &mut sheet).expect("could not encode the extended sheet");
    let rebuilt = to_kernel_body(&mut k, &record, false).expect("the extended face did not recertify");
    let id = rebuilt.face_list()[0];
    let face = rebuilt.face(id).unwrap().surface.as_ref().unwrap();
    let SurfaceKind::ProceduralBlend(blend) = face.kind() else { panic!("expected a certified blend") };
    let (_, rate, swapped) = blend.definition_map();
    print!("{name}");
    for station in [0.31, 0.5, 0.79] {
        let a = side.point(source, station);
        let b = side.point(&outer, station);
        for fraction in [0., 0.33, 0.72] {
            let uv = a + (b - a) * fraction;
            let st = blend.definition_parameters(uv);
            let jet = blend.evaluate_definition(&k, st.x, st.y, 1, 1).unwrap();
            let ds = jet[1][0] * rate[0];
            let dt = jet[0][1] * rate[1];
            let (du, dv) = if swapped { (dt, ds) } else { (ds, dt) };
            emit([uv.x, uv.y]);
            for value in [jet[0][0], du, dv] {
                emit([value.x, value.y, value.z]);
            }
        }
    }
    let mut forged = record;
    let SurfaceRecord::Blend { definition } = &mut forged.faces[0].surface else { panic!("missing blend record") };
    let BlendDefinition::Procedural(d) = &mut **definition else { panic!("expected a procedural record") };
    d.map.a[1] += 0.2;
    print!("\t{}", u8::from(to_kernel_body(&mut k, &forged, false).is_err()));
    println!();
}

fn report(k: &Kernel, name: &str, original_bound: f64, side: BoxSide,
    domain: &solidcore::geom::extent2d::Extent2d, extended: Extended) -> Result<()>
{
    let SurfaceKind::ProceduralBlend(blend) = extended.surface.kind() else { panic!("expected a blend") };
    let grown = extended.surface.natural_uv_domain_with_nurb(k)?;
    let (a, b) = (side.point(domain, 0.5), side.point(&grown, 0.5));
    print!("{name}\t1");
    emit([original_bound, blend.bound(), extended.extension, extended.across.enclosure.lower, extended.across.enclosure.upper,
        side.at(&grown)]);
    for scale in [0., 0.35, 0.7, 1.] {
        let uv = a + (b - a) * scale;
        let net = blend.net().evaluate_point(uv)?;
        let st = blend.definition_parameters(uv);
        let jet = blend.evaluate_definition(k, st.x, st.y, 1, 1)?;
        for value in [net, jet[0][0], jet[1][0], jet[0][1]] {
            emit([value.x, value.y, value.z]);
        }
    }
    println!();
    Ok(())
}

fn blend(kernel: &Kernel, order: u32, interior: bool, equal_area: bool, pole: bool, build_spine: bool) -> Result<Surface> {
    let origin = Vec3::ZERO;
    let first = Surface::from(BSplineSurface::create_bilinear_surface(origin, Vec3::new(20., 0., 0.),
        Vec3::new(0., 0., 10.), Vec3::new(20., 0., 10.))?);
    let second = Surface::from(BSplineSurface::create_bilinear_surface(origin, Vec3::new(20., 0., 0.),
        Vec3::new(0., 10., 0.), Vec3::new(20., 10., 0.))?);
    let mut leader = BSplineCurve::create_line_segment(3, Vec3::new(0., 2., 2.), Vec3::new(10., 2., 2.))?;
    let seed = BSplineCurve::create_line_segment(3, Vec3::new(0., 0.2, 0.), Vec3::new(0.5, 0.2, 0.))?;
    let shape = if equal_area { GN_THUMBWEIGHT_EQUAL_AREA } else if pole { 0.99 } else { 0.3 };
    if (order >= 2 && !pole) || build_spine {
        let mut rail_a = BSplineCurve::create_line_segment(3, Vec3::new(0., 0., 2.), Vec3::new(10., 0., 2.))?;
        let mut rail_b = BSplineCurve::create_line_segment(3, Vec3::new(0., 2., 0.), Vec3::new(10., 2., 0.))?;
        let (mut seed_a, mut seed_b) = (seed.clone(), seed);
        let rails = [&mut rail_a, &mut rail_b];
        let seeds = [&mut seed_a, &mut seed_b];
        let faces = [&first, &second];
        let blend = if order == 0 {
            let sizes = ChamferDefinition::new(ChamferSize::Distances([2., 2.]), FRAC_PI_2)?;
            GnSectionFsg::chord().build_chord(kernel, &leader, rails, 1e-7, faces, seeds, [2.; 2], sizes)?
        } else {
            let mut generator = if order == 1 {
                GnSectionFsg::circle(ArcSection { approximate_arcs: false, ..ArcSection::default() })
            } else {
                GnSectionFsg::new(order as usize, shape)
            };
            generator.build_given_ball(kernel, &mut leader, rails, 1e-7, faces, seeds, 2., None)?
        };
        return Ok(blend.expect("could not build the blend"));
    }
    let chord = order == 0 || pole;
    let profile = if chord { vec![(0., 2., 1.), (2., 0., 1.)] }
        else { vec![(0., 2., 1.), (0., 0., FRAC_1_SQRT_2), (2., 0., 1.)] };
    let v = [vec![0.; profile.len()], vec![1.; profile.len()]].concat();
    let rows = [SHIFT, 10. + SHIFT].into_iter().map(|x| profile.iter().map(|&(y, z, w)|
        CPoint::new(x * w, y * w, z * w, w)).collect()).collect();
    let mut net = BSplineSurface::from_nurb(srf_basic::Surface::new(rows, 1, profile.len() - 1,
        vec![0., 0., 1., 1.], v)?, !chord);
    if interior {
        net.insert_knots(SurfParamType::V, &[0.5])?;
    }
    let input = BlendDefinitionInput {
        supports: [&first, &second], sides: [-1., 1.], offsets: [2., 2.], law: None,
        order, thumbweight: if pole { shape } else { 0. }, leader: &leader, seeds: [&seed, &seed],
        bound: if pole { 3. } else { BOUND },
        chamfer: if order == 0 { Some(ChamferDefinition::new(ChamferSize::Distances([2., 2.]), FRAC_PI_2)?) } else { None },
    };
    Ok(Surface::from(ProceduralBlend::create(kernel, &net, &input, |n, w| GnSectionFsg::is_valid(n as usize, w))?))
}

fn emit<const N: usize>(values: [f64; N]) {
    for value in values {
        print!("\t{value:.17e}");
    }
}
