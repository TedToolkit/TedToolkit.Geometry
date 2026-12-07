// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use std::error::Error;
use std::f64::consts::FRAC_PI_2;

use solidcore::{Brep, Kernel, Vec3,
    curve::composite_curve::OffsetMapAttribute,
    error::EntityRef,
    geom::{axis2_placement::Axis2Placement, tol::USE_DEFAULT},
    nurbs::{b_spline_curve::{BSplineCurve, NurbCircleParam}, b_spline_surface::{BSplineSurface, SurfParamType},
        math::CPoint, srf_basic},
    primitive::primitive_creation::p3::{OffsetRuleOptions, ruled_surface_from_offset},
    surface::{procedural_blend::{BlendDefinitionInput, ProceduralBlend, chamfer::{ChamferDefinition, ChamferSize}},
        surface::{Surface, SurfaceKind}},
    topology::brep::{p3::{edit_brep, new_brep}, p8::{FaceBuildEnv, create_face_from_surface}},
};
use solidcore_ops::{blend_definition::{adopt, definitions}, error::Error as OpsError};

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let p = Vec3::new;
    let line = |a, b| BSplineCurve::create_line_segment(3, a, b);
    let arc = |center, a, b| BSplineCurve::create_arc_from_points(center, a, b, NurbCircleParam::Quadratic);
    let a = line(p(0., 0., 0.), p(8., 0., 0.))?;
    let b = line(p(8., 0., 0.), p(0., 0., 0.))?;
    let mut lifted = line(p(0., 2., 0.), p(8., 2., 0.))?;
    lifted.degree_elevate(3)?;
    let translation = Axis2Placement::new(p(0., 0., 4.), p(1., 0., 0.), p(0., 1., 0.));
    let rotated = Axis2Placement::new(p(2., 3., 4.), p(0., 1., 0.), p(-1., 0., 0.));
    let rotation = |movement| OffsetRuleOptions {
        tolerance: 1e-5, same_point_tolerance: 1e-8, offset: 1., movement, surface_intersection: false,
    };
    let arc_generator = arc(Vec3::ZERO, p(2., 0., 0.), p(0., 2., 0.))?;
    let arc_next = line(p(0., 2., 0.), p(-3., 2., 0.))?;
    let map = |corner, index| Some(OffsetMapAttribute::new(0, corner, true, 0, index, 1, None, 0.));
    for (key, mut offset, mut generators, corner, rational, movement) in [
        ("segment", lifted, [a.clone(), b.clone()], false, false, rotated),
        ("corner-low", line(p(-0.5, 0., 0.), p(0., 0.5, 0.))?, [a.clone(), b.clone()], true, false, translation),
        ("corner-high", line(p(8., 0.5, 0.), p(8.5, 0., 0.))?, [a, b], true, false, translation),
        ("rational-corner", arc(p(0., 2., 0.), p(1., 2., 0.), p(0., 3., 0.))?,
            [arc_generator.clone(), arc_next.clone()], true, true, translation),
        ("arc-apex", arc(Vec3::ZERO, p(0., 1., 0.), p(1., 0., 0.))?, [arc_generator, arc_next], false, true, translation),
    ] {
        let domains = [generators[0].natural_interval(), generators[1].natural_interval()];
        let (wall, _) = ruled_surface_from_offset(&k, &mut offset, map(corner, 0), &mut generators, domains,
            rational, &mut [true; 2], &mut false, rotation(movement))?;
        let mut values = vec![wall.degree(SurfParamType::U) as f64, wall.degree(SurfParamType::V) as f64];
        let domain = wall.natural_uv_domain();
        let surface = Surface::from(wall);
        for u in [0., 0.25, 0.73, 1.] {
            for v in [0., 0.17, 0.6, 1.] {
                let point = surface.evaluate_point(&k, domain.evaluate(u, v))?;
                values.extend([point.x, point.y, point.z]);
            }
        }
        emit(key, values);
    }

    let tiny = line(Vec3::ZERO, p(1e-6, 0., 0.))?;
    let domains = [tiny.natural_interval(); 2];
    let mut refusals = Vec::new();
    for source in [map(false, 0), map(false, 9), None] {
        let refused = ruled_surface_from_offset(&k, &mut tiny.clone(), source, &mut [tiny.clone(), tiny.clone()],
            domains, false, &mut [true; 2], &mut false, rotation(translation)).is_err();
        refusals.push(f64::from(refused));
    }
    emit("refusals", refusals);
    observe_blend(&mut k)?;
    Ok(())
}

fn observe_blend(k: &mut Kernel) -> Result<(), Box<dyn Error>> {
    let p = Vec3::new;
    let first = Surface::from(BSplineSurface::create_bilinear_surface(Vec3::ZERO, p(20., 0., 0.),
        p(0., 0., 10.), p(20., 0., 10.))?);
    let second = Surface::from(BSplineSurface::create_bilinear_surface(Vec3::ZERO, p(20., 0., 0.),
        p(0., 10., 0.), p(20., 10., 0.))?);
    let leader = BSplineCurve::create_line_segment(3, p(0., 2., 2.), p(10., 2., 2.))?;
    let seed = BSplineCurve::create_line_segment(3, p(0., 0.2, 0.), p(0.5, 0.2, 0.))?;
    let net_at = |shift: f64| {
        let rows = (0..=3).map(|i| {
            let x = f64::from(i) * 10. / 3. + shift;
            vec![CPoint::new(x, 0., 2., 1.), CPoint::new(x, 2., 0., 1.)]
        }).collect();
        srf_basic::Surface::new(rows, 3, 1, vec![0., 0., 0., 0., 1., 1., 1., 1.], vec![0., 0., 1., 1.])
            .map(|net| BSplineSurface::from_nurb(net, false))
    };
    let net = net_at(0.00025)?;
    let input = BlendDefinitionInput {
        supports: [&first, &second], sides: [-1., 1.], offsets: [2., 2.], law: None, order: 0, thumbweight: 0.,
        leader: &leader, seeds: [&seed, &seed], bound: 0.001,
        chamfer: Some(ChamferDefinition::new(ChamferSize::Distances([2., 2.]), FRAC_PI_2)?),
    };
    let source = sheet(k, Surface::from(ProceduralBlend::create(k, &net, &input, |_, _| true)?))?;
    let attached = definitions(k, &source)?;
    let def = attached[0].as_ref().ok_or("missing procedural definition")?;
    let mut target = sheet(k, Surface::from(net))?;
    let mut values = vec![attached.len() as f64, f64::from(definitions(k, &target)?[0].is_none())];
    adopt(k, &mut target, &[(0, def)]).map_err(|e| format!("adopt: {e}"))?;
    values.push(f64::from(definitions(k, &target)?[0].is_some()));
    let surface = target.face(target.face_list()[0])?.surface.as_ref().ok_or("missing adopted surface")?;
    let SurfaceKind::ProceduralBlend(blend) = surface.kind() else { return Err("expected a procedural surface".into()); };
    values.push(blend.bound());
    for (u, v) in [(0., 0.), (0.27, 0.64), (1., 1.)] {
        let uv = surface.natural_uv_domain_if_built().evaluate(u, v);
        let net = blend.net().evaluate_point(uv)?;
        let st = blend.definition_parameters(uv);
        let physical = blend.evaluate_definition(k, st.x, st.y, 0, 0)?[0][0];
        values.extend([net.x, net.y, net.z, physical.x, physical.y, physical.z]);
    }
    let mut mismatch = sheet(k, Surface::from(net_at(0.2)?))?;
    values.push(f64::from(matches!(adopt(k, &mut mismatch, &[(0, def)]), Err(OpsError::DefinitionNotCertified { .. }))));
    values.push(f64::from(matches!(adopt(k, &mut target, &[(1, def)]), Err(OpsError::Argument))));
    emit("blend-definition", values);
    Ok(())
}

fn sheet(k: &mut Kernel, surface: Surface) -> solidcore::Result<Brep> {
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    let domain = surface.natural_uv_domain_if_built();
    edit_brep(k, &mut body, |k, b, scope| {
        let key_of = scope.env.key_of;
        let this_face = |face| key_of(EntityRef::Face(face));
        let mut fenv = FaceBuildEnv { env: scope.env, marks: &mut scope.marks, this_face: &this_face };
        create_face_from_surface(k, b, Some(surface), &domain, &mut fenv)
    })?;
    Ok(body)
}

fn emit(key: &str, values: Vec<f64>) {
    print!("{key}");
    for number in values { print!("\t{number:.17e}"); }
    println!();
}
