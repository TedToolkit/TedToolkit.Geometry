// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the extruded parabola in solidcore/src/surface/offset_definition.rs.

use solidcore::{
    Kernel,
    geom::tol::USE_DEFAULT,
    math::Point2,
    nurbs::{
        b_spline_surface::{BSplineSurface, p1::SurfParamType},
        math::{CPoint, NOW},
        srf_basic::{Direction, Surface as Nurb},
        srf_tool::p1::insert_knot,
    },
    offset::construction::sheets::certified_offset,
    surface::{offset_definition::certified_sheet_surface, surface::Surface},
    topology::brep::{p3::new_brep, sheet::face_on},
};
use solidcore_ops::{Body, face_surface::FaceSurface};
use solidcore_record::brep::{Brep, Surface as RecordSurface, blend::BlendDefinition};
use std::error::Error;

fn row(key: &str, data: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in data {
        print!("\t{value:.17e}");
    }
    println!();
}

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "offset face definition capture panicked")??;
    Ok(())
}

fn capture() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    for (name, distance, mapped, rational) in [
        ("identity", 2., false, false), ("mapped", -1.25, true, false), ("rational-basis", 1.5, false, true),
    ] {
        let original = Nurb::new(
            [(-10., 0., 1.), (0., 10., 0.85), (10., 0., 1.)].into_iter().map(|(x, y, weight)| {
                if rational {
                    vec![CPoint::new(x * weight, y * weight, 0., weight), CPoint::new(x * weight, y * weight, 20. * weight, weight)]
                } else {
                    vec![CPoint::new(x, y, 0., NOW), CPoint::new(x, y, 20., NOW)]
                }
            }).collect(),
            2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.],
        )?;
        let base = insert_knot(&original, 1. / 3., 1, Direction::U)?;
        let made = certified_offset(&kernel, &base, distance, 1e-6)?;
        let mut surface = certified_sheet_surface(made.surface,
            Surface::from(BSplineSurface::from_nurb(base.clone(), false)), distance, made.bound)?;
        if mapped {
            surface.reverse(&kernel, SurfParamType::U)?;
            surface.swap_uv(&kernel)?;
        }
        let mut body = new_brep(&mut kernel, USE_DEFAULT, USE_DEFAULT)?;
        let domain = surface.natural_uv_domain_if_built();
        face_on(&mut kernel, &mut body, surface.clone(), &domain)?;
        body.refresh_cached_topology();
        let (record, _) = Body::from_kernel(body).to_record()?;
        let definition = surface.offset_definition().expect("the retained definition");
        let stored = record_offset(&record);
        row(&format!("{name}-definition"), [stored.distance, stored.bound, stored.map.a[0],
            stored.map.a[1], stored.map.b[0], stored.map.b[1], f64::from(stored.map.swapped)]);
        println!("record\t{name}\t{}", serde_json::to_string(&record)?);
        let face = FaceSurface::of(&record, 0)?;
        for (point, uv) in [[0.14, 0.31], [0.48, 0.59], [0.82, 0.76]].into_iter().enumerate() {
            let partials = definition.evaluate_definition_partials(&kernel, Point2::new(uv[0], uv[1]), 3, 3)?;
            row(&format!("{name}-{point}"), uv.into_iter()
                .chain(partials.into_iter().flatten().flat_map(|d| [d.x, d.y, d.z]))
                .chain(face.point(uv)?).chain(face.normal(uv)?));
        }
        let mut bad = record.clone();
        let RecordSurface::Blend { definition } = &mut bad.faces[0].surface else { unreachable!() };
        let BlendDefinition::Offset(data) = definition.as_mut() else { unreachable!() };
        data.distance += 0.001;
        assert!(FaceSurface::of(&bad, 0).is_err());
        let mut past = record.clone();
        let RecordSurface::Blend { definition } = &mut past.faces[0].surface else { unreachable!() };
        let BlendDefinition::Offset(data) = definition.as_mut() else { unreachable!() };
        data.map.a[0] += 0.1;
        assert!(FaceSurface::of(&past, 0).is_err());
        if name == "identity" {
            let mut bent = record.clone();
            let Some(RecordSurface::Spline { points, .. }) = bent.faces[0].nurbs.as_mut() else { unreachable!() };
            points[0][0][0] += 0.001;
            assert!(FaceSurface::of(&bent, 0).is_err());
            for (case, weight) in [("unit-weights", 1.), ("nonunit-weights", 2.)] {
                let mut weighted = record.clone();
                let RecordSurface::Spline { u_knots, v_knots, points } = weighted.faces[0].nurbs.take().unwrap()
                    else { panic!("the polynomial offset form") };
                let homogeneous = points.into_iter().map(|r| r.into_iter()
                    .map(|[x,y,z]| [weight*x,weight*y,weight*z,weight]).collect()).collect();
                weighted.faces[0].nurbs = Some(RecordSurface::RationalSpline { u_knots, v_knots, homogeneous });
                let accepted = FaceSurface::of(&weighted, 0).is_ok();
                assert_eq!(accepted, weight == 1.);
                row(case, [f64::from(accepted)]);
            }
        }
    }
    Ok(())
}

fn record_offset(record: &Brep) -> &solidcore_record::brep::blend::OffsetDefinitionRecord {
    let RecordSurface::Blend { definition } = &record.faces[0].surface else { panic!("the certified offset face") };
    let BlendDefinition::Offset(offset) = definition.as_ref() else { panic!("the certified offset definition") };
    offset
}
