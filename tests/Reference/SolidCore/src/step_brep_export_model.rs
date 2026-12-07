use solidcore::{Kernel, math::Point3, primitive::api_primitives};
use solidcore::curve::{crv_on_surf::CrvOnSurf, curve::Curve};
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent2d::Extent2d;
use solidcore::math::Vec3;
use solidcore::nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic, math::{CPoint, NOW}, srf_basic};
use solidcore::surface::surface::Surface;
use solidcore::topology::edge::start_end_vertices;
use solidcore_convert::brep::to_kernel_body;
use solidcore_record::step::model::{Body, BodyKind, Bound, Model};
use solidcore_step::{p21, topology::read_solid, units};
use std::{collections::BTreeMap, error::Error};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let exchange = p21::parse(include_str!("../../Step/step_voids.stp"))?;
    let faceted = p21::parse(include_str!("../../Step/step_faceted.stp"))?;
    let mut kernel = Kernel::default();
    for (name, id, source) in [("box", 10, &exchange), ("one", 50, &exchange), ("two", 51, &exchange), ("sheet", 89, &faceted)] {
        let solid = read_solid(source, id, units::Context::default())?;
        let brep = to_kernel_body(&mut kernel, &solid.brep, true)?;
        emit(name, &step_export::brep_to_model(&brep)?, name != "sheet");
    }
    let cylinder = api_primitives::create_cylinder(&mut kernel, Point3::new(0.0, 0.0, 0.0), 3., 4.)?;
    let model = step_export::brep_to_model(&cylinder)?;
    emit("cylinder", &model, false);
    let body = &model.bodies[0];
    let mut seams = Vec::new();
    let mut seam_separation = 0.0f64;
    let mut wall_curves = 0;
    let mut stations = 0;
    let mut height_min = f64::INFINITY;
    let mut height_max = f64::NEG_INFINITY;
    let mut max_angular_span = 0.0f64;
    for face in &body.faces {
        for (loop_index, bound) in face.loops.iter().enumerate() {
            let Bound::Edges(uses) = &bound.bound else { continue };
            let mut by_edge = BTreeMap::new();
            for (use_index, edge_use) in uses.iter().enumerate() {
                let entry = by_edge.entry(edge_use.edge).or_insert(Vec::new());
                let pcurve = model.pcurves.get(&(face.step_id, loop_index, use_index));
                entry.push(pcurve);
                if matches!(face.surface, solidcore_record::step::model::Surface::Cone { .. } |
                    solidcore_record::step::model::Surface::Cylinder { .. })
                    && let Some(curves) = pcurve
                {
                    for curve in curves {
                        wall_curves += 1;
                        stations += curve.len();
                        let umin = curve.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
                        let umax = curve.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
                        max_angular_span = max_angular_span.max(umax - umin);
                        for point in curve {
                            height_min = height_min.min(point[1]);
                            height_max = height_max.max(point[1]);
                        }
                    }
                }
            }
            for entries in by_edge.values().filter(|entries| entries.len() > 1) {
                seams.push(entries.len() as f64);
                seams.push(entries.iter().filter(|sample| sample.is_some()).count() as f64);
                if let [Some(a), Some(b)] = entries.as_slice() {
                    seam_separation = seam_separation.max((a[0][0][0] - b[0][0][0]).abs());
                }
            }
        }
    }
    emit_row("cylinder-seams", &seams);
    emit_row("cylinder-chart", &[wall_curves as f64, stations as f64, seam_separation, max_angular_span, height_max - height_min]);
    let sheet = read_solid(&faceted, 89, units::Context::default())?;
    capture_surface_trace(&mut kernel, &sheet.brep)?;
    capture_swept_faces(&mut kernel)?;
    Ok(())
}

fn capture_swept_faces(kernel: &mut Kernel) -> Result<(), Box<dyn Error>> {
    use solidcore::curve::{ellipse::{Ellipse, p2::EllipseOptions}, line::Line};
    use solidcore::surface::{surf_of_extrusion::SurfOfExtrusion, surf_of_revolution::SurfOfRevolution};
    use solidcore::topology::{brep::{p2::edgeuses, sheet::sheet_on}, edgeuse::p3::get_or_create_uv_trim_curve};
    use solidcore_record::step::model::Surface as StepSurface;

    let origin = Point3::new(0., 0., 0.);
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let domain = Extent2d::from_bounds(0., 0., 90., 1.);
    let mut line = Line::from_points(Point3::new(10., 0., 0.), Point3::new(10., 0., 20.), 3);
    line.make_nurb()?;
    let revolved = SurfOfRevolution::new(kernel, Curve::from(line), origin, x, y, domain, false)?;
    let circle = Ellipse::new_circle(kernel, origin, x, y, Extent1d::from_min_max(0., 90.), 10.,
        &EllipseOptions { dim: 3, ..EllipseOptions::default() })?;
    let extruded = SurfOfExtrusion::new(kernel, Curve::from(circle), origin, Vec3::new(0., 0., 20.), domain, false)?;

    for (name, surface, expected_kind) in [("sweep-revolution", Surface::from(revolved), 1.), ("sweep-extrusion", Surface::from(extruded), 2.)] {
        let (mut brep, _) = sheet_on(kernel, surface, 1e-6)?;
        for edge_use in edgeuses(&brep, None)? {
            get_or_create_uv_trim_curve(kernel, &mut brep, edge_use, false, false, true)?.status?;
        }
        let model = step_export::brep_to_model(&brep)?;
        let face = &model.bodies[0].faces[0];
        let kind = match face.surface {
            StepSurface::Revolution { .. } => 1.,
            StepSurface::Extrusion { .. } => 2.,
            _ => 0.,
        };
        assert_eq!(kind, expected_kind);
        let curves: Vec<_> = model.pcurves.iter().filter(|((id, _, _), _)| *id == face.step_id)
            .flat_map(|(_, curves)| curves).collect();
        let span = |axis: usize| {
            let values = || curves.iter().flat_map(|curve| curve.iter().map(|point| point[axis]));
            values().fold(f64::NEG_INFINITY, f64::max) - values().fold(f64::INFINITY, f64::min)
        };
        emit_row(name, &[kind, curves.len() as f64, curves.iter().map(|curve| curve.len()).sum::<usize>() as f64, span(0), span(1)]);
    }
    Ok(())
}

fn capture_surface_trace(kernel: &mut Kernel, sheet: &solidcore_record::brep::Brep) -> Result<(), Box<dyn Error>> {
    let mut brep = to_kernel_body(kernel, sheet, true)?;
    let id = brep.edge_list()[0];
    let (start, end) = start_end_vertices(&brep, id)?;
    let a = solidcore::topology::vertex::point(&brep, start.ok_or("missing start")?)?;
    let b = solidcore::topology::vertex::point(&brep, end.ok_or("missing end")?)?;
    let d = b - a;
    let points = [-1., 2.].into_iter().map(|u| [-1., 2.].into_iter().map(|v| {
        CPoint::from_point(a + d * u + Vec3::new(0., 0., u - v))
    }).collect()).collect();
    let knots = vec![-1., -1., 2., 2.];
    let support = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(points, 1, 1, knots.clone(), knots)?, false));
    let bounds = Extent2d::from_bounds(-1., -1., 2., 2.);
    let controls = [-0.3125, 0.1875, 1.6875].map(|t| CPoint::new(t, t, 0., NOW)).to_vec();
    let uv = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(controls, 2, vec![0., 0., 0., 1., 1., 1.])?, 2, false));
    let trace = Curve::from(CrvOnSurf::new(kernel, uv, support, Some(bounds), 3)?);
    let interval = Extent1d::from_min_max(0.25, 0.75);
    let edge = brep.edge_mut(id)?;
    edge.curve = Some(trace);
    edge.interval = interval;
    edge.tolerance = 2e-6;

    let model = step_export::brep_to_model(&brep)?;
    let edge = &model.bodies[0].edges[0];
    let solidcore_record::step::model::Curve::BSpline(fit) = &edge.curve else {
        return Err("export did not produce a spatial spline".into());
    };
    let knots: Vec<_> = fit.knots.iter().zip(&fit.mults).flat_map(|(&knot, &repeat)| std::iter::repeat_n(knot, repeat as usize)).collect();
    let weights = fit.weights.as_deref();
    let controls = fit.points.iter().enumerate().map(|(i, &[x, y, z])| {
        let w = weights.map_or(1., |weights| weights[i]);
        CPoint::new(w*x, w*y, w*z, if weights.is_some() { w } else { NOW })
    }).collect();
    let fit = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(controls, fit.degree as usize, knots)?, 3, weights.is_some()));
    let mut result = vec![edge.t_start, edge.t_end, fit.natural_interval().min(), fit.natural_interval().max()];
    for i in 0..=8 {
        let param = 0.25 + f64::from(i) / 16.;
        let point = fit.evaluate_point(kernel, param)?;
        result.extend([point.x, point.y, point.z]);
    }
    emit_row("surface-trace", &result);
    Ok(())
}

fn emit(name: &str, model: &Model, planar_shell_volume: bool) {
    let mut output = vec![model.bodies.len() as f64];
    for body in &model.bodies {
        let kind = match body.kind {
            BodyKind::ManifoldSolid => 0.,
            BodyKind::SolidWithVoids => 1.,
            BodyKind::Faceted => 2.,
            BodyKind::ShellModel => 3.,
        };
        output.extend([kind, body.shells.len() as f64, body.vertices.len() as f64, body.edges.len() as f64, body.faces.len() as f64]);
        for shell in &body.shells {
            let mut bounds = 0;
            let mut uses = 0;
            let mut shared = BTreeMap::new();
            let mut volume = 0.;
            for &face_index in &shell.faces {
                let face = &body.faces[face_index];
                bounds += face.loops.len();
                for bound in &face.loops {
                    if let Bound::Edges(edges) = &bound.bound {
                        uses += edges.len();
                        for edge in edges {
                            *shared.entry(edge.edge).or_insert(0) += 1;
                        }
                        if planar_shell_volume {
                            volume += loop_volume(body, edges);
                        }
                    }
                }
            }
            output.extend([f64::from(shell.closed), f64::from(shell.orientation), shell.faces.len() as f64,
                bounds as f64, uses as f64, shared.values().filter(|n| **n == 2).count() as f64, volume]);
        }
    }
    emit_row(name, &output);
}

fn loop_volume(body: &Body, uses: &[solidcore_record::step::model::OrientedEdge]) -> f64 {
    let vertices: Vec<_> = uses.iter().map(|occurrence| {
        let edge = &body.edges[occurrence.edge];
        body.vertices[if occurrence.forward { edge.start } else { edge.end }].point
    }).collect();
    if vertices.len() < 3 {
        return 0.;
    }
    let a = vertices[0];
    vertices[1..].windows(2).map(|pair| {
        let b = pair[0];
        let c = pair[1];
        (a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) +
            a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.
    }).sum()
}

fn emit_row(key: &str, values: &[f64]) {
    print!("export-model-{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
