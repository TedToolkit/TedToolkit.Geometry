use solidcore::{Kernel, eval::CurveEval, mass::integrator::properties::{brep_area, brep_volume_default}};
use solidcore_convert::{brep::to_kernel_body, curve};
use solidcore_ops::pcurve;
use solidcore_record::brep::{Curve, Loop, Shell, Surface};
use solidcore_step::{p21, topology::read_solid, units};
use solidcore_tess::{MeshTolerance, plan};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let source = include_str!("../../Step/step_faceted.stp");
    let exchange = p21::parse(source)?;
    for (key, original) in [
        ("reversed-corner-bound", "#482=FACE_OUTER_BOUND('',#481,.T.);"),
        ("reversed-corner-face", "#483=ADVANCED_FACE('',(#482),#131,.T.);"),
    ] {
        let reversed = source.replace(original, &original.replace(".T.", ".F."));
        let exchange = p21::parse(&reversed)?;
        let context = units::context(&exchange, 1249);
        let record = read_solid(&exchange, 484, context).map_err(|error| format!("{key}: {error}"))?.brep;
        let (index, corner) = record.vertices.iter().enumerate()
            .max_by(|(_, a), (_, b)| a.tolerance.total_cmp(&b.tolerance)).ok_or("Expected a joined corner")?;
        let incident = record.edges.iter().filter(|edge| edge.vertices.contains(&(index as u32))).count();
        let [x, y, z] = corner.point;
        println!("{key}\t{}\t{}\t{incident}\t{x:.17e}\t{y:.17e}\t{z:.17e}\t{:.17e}",
            record.vertices.len(), record.edges.len(), corner.tolerance);
    }
    for (key, id) in [
        ("explicit", 51), ("implicit", 66), ("hole", 89),
        ("slits-explicit", 134), ("slits-inferred", 136), ("slits-vertex", 140),
        ("slits-spline", 160),
        ("same-sense-hole", 166), ("marked-hole", 168), ("clockwise-outer", 170), ("spline-hole-sense", 172),
        ("tangent-bore", 364), ("two-contacts", 374), ("contact-chain", 384),
        ("twin-rims", 437), ("twin-spline", 452), ("tolerant-corner", 484),
        ("repaired-line", 521), ("tolerant-lines", 549), ("tolerant-circle", 557),
        ("extrusion-up", 573), ("extrusion-down", 579), ("extrusion-nurbs", 591), ("extrusion-offset", 598),
        ("parabola-edge", 638), ("hyperbola-edge", 653),
        ("extruded-line", 705), ("extruded-spline", 731),
        ("extruded-half-ellipse", 789), ("extruded-full-ellipse", 799),
        ("extruded-parabola", 802), ("extruded-hyperbola", 836),
        ("extruded-oblique-ellipse", 871), ("extruded-polyline", 883),
        ("revolved-frustum-up-seam", 945), ("revolved-frustum-down-seam", 946),
        ("revolved-frustum-up-band", 947), ("revolved-frustum-down-band", 948),
        ("revolved-ellipse", 1041), ("revolved-parabola", 1000),
        ("revolved-quadratic", 1006), ("revolved-hyperbola", 1039),
        ("revolved-ellipse-poles", 1065),
        ("polyline-across", 1089), ("polyline-across-reverse", 1090),
        ("polyline-at-seam", 1110), ("polyline-restarted", 1111), ("polyline-loop-of-open", 1112),
        ("polyline-open-tolerant", 1135),
        ("spline-circle-disk", 1175), ("spline-circle-quarter", 1197),
        ("spline-circle-sense-fallback", 1198), ("spline-circle-authored-uv", 1213), ("spline-circle-unrolled", 1226),
    ] {
        let solid = read_solid(&exchange, id, units::Context::default()).map_err(|error| format!("{key}: {error}"))?;
        if matches!(id, 364 | 374 | 384) {
            let joined = solid.notes.iter().any(|note| note.contains("made one loop"));
            let retained = solid.notes.iter().any(|note| note.contains("loops touch at"));
            print!("{key}-contacts\t{}\t{}", u8::from(joined), u8::from(retained));
            for loop_ in &solid.brep.faces[0].loops {
                let Loop::Edges { edges } = loop_ else { return Err("Expected a contact edge loop".into()); };
                print!("\t{}", edges.len());
            }
            println!();
        }
        if matches!(id, 573 | 579 | 591 | 598) {
            let Surface::Cylinder { radius, frame } = &solid.brep.faces[1].surface else {
                return Err("Expected the extrusion to become a cylinder".into());
            };
            println!("{key}-support\t{radius:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
                frame.origin[0], frame.origin[1], frame.origin[2]);
        }
        if id == 598 {
            let Surface::Plane { origin, .. } = &solid.brep.faces[2].surface else {
                return Err("Expected an offset planar cap".into());
            };
            println!("offset-plane\t{:.17e}\t{:.17e}\t{:.17e}", origin[0], origin[1], origin[2]);
        }
        if matches!(id, 521 | 549 | 557) {
            print!("{key}-reach\t{}", u8::from(solid.notes.iter().any(|note| note.contains("segment between them"))));
            for vertex in &solid.brep.vertices {
                print!("\t{:.17e}", vertex.tolerance);
            }
            println!();
        }
        let record = solid.brep;
        if matches!(id, 1175 | 1197 | 1198 | 1213 | 1226) {
            let edge = record.edges.iter().find(|edge| matches!(edge.curve, Curve::Circle { .. } | Curve::RationalSpline { .. }))
                .ok_or("Expected a circle or rational spline edge")?;
            let evaluation = curve(edge.parameters())?;
            let evaluator = CurveEval::new(&evaluation)?;
            let [lo, hi] = edge.interval;
            print!("{key}-edge\t{}\t{lo:.17e}\t{hi:.17e}", u8::from(matches!(edge.curve, Curve::Circle { .. })));
            for station in [0.0, 0.5, 1.0] {
                let p = evaluator.point(lo + station * (hi - lo)).ok_or("Missing circle edge station")?;
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
            }
            println!();
        }
        if matches!(id, 1089 | 1090 | 1110 | 1111 | 1112 | 1135) {
            let edge = record.edges.iter().find(|edge| matches!(edge.curve, Curve::Polyline { .. } | Curve::Spline { .. }))
                .ok_or("Expected a polyline or its restarted spline")?;
            let support = curve(edge.parameters())?;
            let evaluator = CurveEval::new(&support)?;
            let [lo, hi] = edge.interval;
            let reach = record.vertices.iter().map(|vertex| vertex.tolerance).fold(0.0, f64::max);
            print!("{key}-span\t{lo:.17e}\t{hi:.17e}\t{}\t{reach:.17e}", u8::from(matches!(edge.curve, Curve::Polyline { .. })));
            for station in 0..=8 {
                let parameter = lo + (hi - lo) * f64::from(station) / 8.0;
                let p = evaluator.point(parameter).ok_or("Missing polyline station")?;
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
            }
            println!();
        }
        if matches!(id, 945..=948 | 1000 | 1006 | 1039 | 1041 | 1065) {
            let Surface::PlacedRevolution { profile, axis, forward, .. } = &record.faces[0].surface else {
                return Err("Expected a portable placed revolution".into());
            };
            let (knots, rational) = match profile.as_ref() {
                Curve::Spline { knots, .. } => (knots, false),
                Curve::RationalSpline { knots, .. } => (knots, true),
                _ => return Err("Expected a bounded spline profile".into()),
            };
            let new_seam = solid.notes.iter().any(|note| note.contains("seam edges added"));
            print!("{key}-profile\t{:.17e}\t{:.17e}\t{:.17e}\t{}\t{}", knots[0],
                knots[knots.len() - 1], axis[2], u8::from(*forward), u8::from(new_seam));
            if id >= 974 {
                let support = curve(profile.as_ref())?;
                let evaluation = CurveEval::new(&support)?;
                print!("\t{}", u8::from(rational));
                let (lo, hi) = (knots[0], knots[knots.len() - 1]);
                for fraction in [0.0, 0.25, 0.5, 0.75, 1.0] {
                    let p = evaluation.point(lo + fraction * (hi - lo)).ok_or("Missing meridian sample")?;
                    print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
                }
            }
            println!();
        }
        if matches!(id, 705 | 731 | 789 | 799 | 802 | 836 | 871 | 883) {
            let (u_knots, v_knots, rational) = match &record.faces[0].surface {
                Surface::Spline { u_knots, v_knots, .. } => (u_knots, v_knots, false),
                Surface::RationalSpline { u_knots, v_knots, .. } => (u_knots, v_knots, true),
                _ => return Err("Expected a swept spline surface".into()),
            };
            print!("{key}-domain\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
                u_knots[0], u_knots[u_knots.len() - 1], v_knots[0], v_knots[v_knots.len() - 1]);
            if matches!(id, 789 | 799 | 802 | 836 | 871) {
                print!("\t{}", u8::from(rational));
            }
            println!();
        }
        if matches!(id, 638 | 653) {
            let edge = record.edges.iter().find(|edge| matches!(edge.curve, Curve::Spline { .. } | Curve::RationalSpline { .. }))
                .ok_or("Expected an open-conic spline")?;
            let support = curve(edge.parameters())?;
            let evaluator = CurveEval::new(&support)?;
            let [lo, hi] = edge.interval;
            print!("{key}-samples\t{lo:.17e}\t{hi:.17e}");
            for k in 0..=12 {
                let parameter = lo + (hi - lo) * f64::from(k) / 12.0;
                let point = evaluator.point(parameter).ok_or("Missing open-conic sample")?;
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
            }
            println!();
        }
        if matches!(id, 166 | 168 | 170 | 172) {
            let Shell::Faces { faces, .. } = &record.shells[0] else { return Err("Expected a shell with a face".into()); };
            print!("{key}-loops\t{}", u8::from(!faces[0].forward));
            for boundary in &record.faces[0].loops {
                let Loop::Edges { edges } = boundary else { return Err("Expected a polygon boundary".into()); };
                let points = edges.iter().map(|usage| {
                    let [first, last] = usage.pcurve.interval().ok_or("Missing trim interval")?;
                    pcurve::eval(&usage.pcurve, if usage.forward { first } else { last }).ok_or("Missing trim start")
                }).collect::<Result<Vec<_>, _>>()?;
                let area = points.iter().zip(points.iter().cycle().skip(1))
                    .map(|(a, b)| a[0] * b[1] - a[1] * b[0]).sum::<f64>() * 0.5;
                print!("\t{area:.17e}");
            }
            println!();
        }
        let mut kernel = Kernel::new(&Default::default());
        let mut body = to_kernel_body(&mut kernel, &record, true)?;
        let area = brep_area(&kernel, &mut body, 1e-7).map_err(|error| format!("Facet area: {error:?}"))?;
        let volume = brep_volume_default(&kernel, &mut body, 1e-7)
            .map_err(|error| format!("Facet volume: {error:?}"))?;
        println!("{key}\t{}\t{}\t{}\t{}\t{}\t{area:.17e}\t{volume:.17e}",
            record.vertices.len(), record.edges.len(), record.faces.len(), record.shells.len(), record.regions.len());
        let chord = if id == 549 { 0.025 } else { 0.005 };
        let (planned, stats) = plan(&record, &MeshTolerance::chord(chord), 15.0)?;
        let (mesh, refused) = planned.welded()?;
        if !stats.unmeshed.is_empty() || !refused.is_empty() {
            return Err(format!("Unmeshed {key} facets: {:?}, {refused:?}", stats.unmeshed).into());
        }
        super::measure_mesh(&format!("{key}-mesh"), &mesh);
    }
    print!("errors");
    for id in [72, 76, 79, 154, 156, 157, 164] {
        print!("\t{}", u8::from(read_solid(&exchange, id, units::Context::default()).is_err()));
    }
    println!();
    println!("protected-vertices\t{}", u8::from(read_solid(&exchange, 494, units::Context::default())
        .err().is_some_and(|error| error.to_string().contains("is not closed"))));
    println!("excessive-conic-gap\t{}", u8::from(read_solid(&exchange, 565, units::Context::default())
        .err().is_some_and(|error| error.to_string().contains("off its curve"))));
    println!("offset-collapse\t{}", u8::from(read_solid(&exchange, 604, units::Context::default())
        .err().is_some_and(|error| error.to_string().contains("collapses"))));
    println!("extruded-parallel\t{}", u8::from(read_solid(&exchange, 708, units::Context::default()).is_err()));
    println!("extruded-coplanar\t{}", u8::from(read_solid(&exchange, 832, units::Context::default())
        .err().is_some_and(|error| error.to_string().contains("profile's plane"))));
    println!("extruded-hyperbola-unmatched\t{}", u8::from(read_solid(&exchange, 829, units::Context::default())
        .err().is_some_and(|error| error.to_string().contains("no exact pcurve"))));
    println!("extruded-reversed-trim-offset\t{}", u8::from(read_solid(&exchange, 895, units::Context::default()).is_err()));
    println!("revolved-ellipse-band-refusal\t{}", u8::from(read_solid(&exchange, 974, units::Context::default())
        .err().is_some_and(|error| error.to_string().contains("degenerate seam"))));
    println!("polyline-errors\t{}\t{}",
        u8::from(read_solid(&exchange, 1149, units::Context::default())
            .err().is_some_and(|error| error.to_string().contains("polyline with a repeated point"))),
        u8::from(read_solid(&exchange, 1156, units::Context::default())
            .err().is_some_and(|error| error.to_string().contains("off its curve"))));
    print!("spline-circle-loop-errors");
    for id in [1236, 1246] {
        print!("\t{}", u8::from(read_solid(&exchange, id, units::Context::default())
            .err().is_some_and(|error| error.to_string().contains("closed edge on an open curve"))));
    }
    println!();
    Ok(())
}
