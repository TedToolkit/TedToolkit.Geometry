use solidcore::{Kernel, mass::integrator::properties::{brep_area, brep_volume_default, face_area}};
use solidcore_convert::brep::to_kernel_body;
use solidcore_ops::pcurve::{TrimFace, Trims};
use solidcore_record::brep::{Curve2, Surface};
use solidcore_step::{p21, topology::{read_solid, read_solid_with}, units};
use solidcore_tess::{MeshTolerance, plan};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let exchange = p21::parse(include_str!("../../Step/step_poles.stp"))?;
    let ordinary = units::Context::default();
    let permissive = units::context(&exchange, 72);
    let spline_context = units::context(&exchange, 268);
    for (key, id, context) in [("sphere", 22, ordinary), ("one-pole", 25, ordinary),
        ("cone", 57, ordinary), ("rounded", 67, permissive), ("hemisphere", 83, ordinary), ("rotated", 102, ordinary),
        ("no-pole", 105, ordinary), ("dome-through-poles", 134, ordinary), ("equatorial-dome", 138, ordinary),
        ("authored-meridian", 160, ordinary), ("reversed-meridian", 170, ordinary),
        ("spline-pole", 265, spline_context), ("rational-spline-pole", 266, spline_context),
        ("sphere-complement", 317, ordinary), ("sphere-complement-wrap", 322, ordinary),
        ("sphere-complement-reversed", 326, ordinary),
        ("meridian-slit", 347, ordinary), ("reseated-slit", 360, ordinary),
        ("revolved-polar-slit", 434, ordinary), ("spline-polar-slit", 450, ordinary),
        ("offset-sphere", 474, ordinary), ("offset-cone", 479, ordinary), ("revolved-sphere", 489, ordinary),
        ("revolved-cone-cap", 496, ordinary), ("revolved-sphere-cap", 499, ordinary)]
    {
        let solid = if id == 266 { read_solid_with(&exchange, id, context, &RationalPoleTrims)? }
            else { read_solid(&exchange, id, context)? };
        let record = solid.brep;
        match id {
            474 => {
                let Surface::Sphere { radius, .. } = &record.faces[0].surface else {
                    return Err("Expected an offset sphere".into());
                };
                println!("{key}-radius\t{radius:.17e}");
            }
            479 => {
                let Surface::Cone { radius_at_origin, .. } = &record.faces[0].surface else {
                    return Err("Expected an offset cone".into());
                };
                println!("{key}-radius\t{radius_at_origin:.17e}");
            }
            489 | 496 | 499 => {
                let Surface::PlacedRevolution { profile, forward, .. } = &record.faces[0].surface else {
                    return Err("Expected a sphere described by a placed revolution".into());
                };
                let knots = match profile.as_ref() {
                    solidcore_record::brep::Curve::Spline { knots, .. } if id == 496 => knots,
                    solidcore_record::brep::Curve::RationalSpline { knots, .. } if id != 496 => knots,
                    _ => return Err("Expected a bounded meridian spline".into()),
                };
                println!("{key}-profile\t{:.17e}\t{:.17e}\t{}", knots[0], knots[knots.len() - 1], u8::from(*forward));
            }
            _ => {}
        }
        let sphere_parts = matches!(id, 317 | 322 | 326);
        if sphere_parts && !solid.notes.iter().any(|note| note.contains("outside of their loops")) {
            return Err(format!("Expected the whole-sphere completion for {key}: {:?}", solid.notes).into());
        }
        if matches!(key, "spline-pole" | "rational-spline-pole") {
            solidcore_ops::record_check::validate(&record)?;
            solidcore_ops::record_check::agreement(&record)?;
            if !solid.notes.iter().any(|note| note.contains("1 sides of spline surfaces that close to a point")) {
                return Err(format!("Expected one precise spline pole on {key}: {:?}", solid.notes).into());
            }
            print!("{key}-controls");
            match record.faces.last().ok_or("Missing spline face")?.parameters() {
                Surface::Spline { points, .. } => {
                    for point in points.iter().flatten() {
                        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t1", point[0], point[1], point[2]);
                    }
                }
                Surface::RationalSpline { homogeneous, .. } => {
                    for [x, y, z, w] in homogeneous.iter().flatten() {
                        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{w:.17e}", x / w, y / w, z / w);
                    }
                }
                _ => return Err("Expected a spline support".into()),
            }
            println!();
        }
        let mut kernel = Kernel::new(&Default::default());
        let mut body = to_kernel_body(&mut kernel, &record, true)?;
        if sphere_parts {
            let ids: Vec<_> = body.faces().iter().map(|(id, _)| id).collect();
            let mut areas = ids.into_iter().map(|id| face_area(&kernel, &mut body, id, 1e-7))
                .collect::<Result<Vec<_>, _>>().map_err(|error| format!("Sphere face area: {error:?}"))?;
            areas.sort_by(f64::total_cmp);
            println!("{key}-areas\t{:.17e}\t{:.17e}", areas[0], areas[1]);
        }
        let area = brep_area(&kernel, &mut body, 1e-7).map_err(|error| format!("Pole area: {error:?}"))?;
        let volume = brep_volume_default(&kernel, &mut body, 1e-7)
            .map_err(|error| format!("Pole volume: {error:?}"))?;
        println!("{key}\t{}\t{}\t{}\t{}\t{}\t{area:.17e}\t{volume:.17e}",
            record.vertices.len(), record.edges.len(), record.faces.len(), record.shells.len(), record.regions.len());
        let (planned, stats) = plan(&record, &MeshTolerance::chord(0.02), 15.0)?;
        let (mesh, refused) = planned.welded()?;
        if !stats.unmeshed.is_empty() || !refused.is_empty() {
            return Err(format!("Unmeshed {key} poles: {:?}, {refused:?}", stats.unmeshed).into());
        }
        super::measure_mesh(&format!("{key}-mesh"), &mesh);
    }
    println!("invalid\t{}\t{}", u8::from(read_solid(&exchange, 32, ordinary).is_err()),
        u8::from(read_solid(&exchange, 67, ordinary).is_err()));
    println!("oblique-dome-pcurve-error\t{}", u8::from(read_solid(&exchange, 146, ordinary)
            .err().is_some_and(|error| error.to_string().contains("no exact pcurve"))));
    println!("off-meridian-slit\t{}", u8::from(read_solid(&exchange, 373, ordinary)
        .err().is_some_and(|error| error.to_string().contains("slit off its surface's seam lines"))));
    println!("off-spline-seam-slit\t{}", u8::from(read_solid(&exchange, 454, ordinary)
        .err().is_some_and(|error| error.to_string().contains("slit off its surface's seam lines"))));
    println!("off-revolution-seam-slit\t{}", u8::from(read_solid(&exchange, 464, ordinary)
        .err().is_some_and(|error| error.to_string().contains("slit off its surface's seam lines"))));
    Ok(())
}

struct RationalPoleTrims;

impl Trims for RationalPoleTrims {
    fn trims(&self, face: &TrimFace<'_>) -> Result<Vec<Vec<Curve2>>, String> {
        if !matches!(face.surface, Surface::RationalSpline { .. }) {
            return Err("Expected the rational tetrahedron face".into());
        }
        face.loops.iter().map(|boundary| boundary.iter().map(|usage| {
            let edge = &face.edges[usage.edge as usize];
            let [lo, hi] = edge.interval;
            let [start, end] = edge.vertices.map(|vertex| face.vertices[vertex as usize]);
            // Invert the rational linear side by exchanging its two endpoint weights.
            let homogeneous = match (start[0], end[0], end[2]) {
                (0., 10., 0.) => vec![[0., 0., 2.], [1., 0., 1.]],
                (10., 0., 10.) => vec![[1.5, 0., 1.5], [2., 2., 2.]],
                (0., 0., 10.) => vec![[0., 0., 0.5], [0., 1., 1.]],
                _ => return Err(format!("Unexpected tetrahedron side {start:?} to {end:?}")),
            };
            Ok(Curve2::RationalSpline { knots: vec![lo, lo, hi, hi], homogeneous })
        }).collect()).collect()
    }
}
