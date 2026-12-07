use solidcore::{Kernel, mass::integrator::properties::{brep_area, brep_volume_default}};
use solidcore_convert::brep::to_kernel_body;
use solidcore_record::brep::{Brep, Loop, Surface};
use solidcore_step::{p21, topology::{read_solid, read_solid_with}, units};
use solidcore_tess::{MeshTolerance, plan};
use std::error::Error;

mod torus_trims;

pub fn run() -> Result<(), Box<dyn Error>> {
    let source = include_str!("../../Step/step_bands.stp");
    let exchange = p21::parse(source)?;
    observe("tube", &exchange, 101)?;
    observe("caps-first", &exchange, 103)?;
    observe("sheet", &exchange, 105)?;
    observe("cone", &exchange, 147)?;
    observe("sphere", &exchange, 187)?;
    let rephased = read_solid(&exchange, 645, units::Context::default())?;
    print!("quarter-grid-phase");
    for face in &rephased.brep.faces[..2] {
        let Surface::Cylinder { frame, .. } = &face.surface else {
            return Err("Expected an analytic cylinder label after quarter alignment".into());
        };
        print!("\t{:.17e}\t{:.17e}", frame.x_axis[0], frame.x_axis[1]);
    }
    println!();
    observe_record("quarter-grid", &rephased.brep)?;
    observe("quarter-grid-cap-sense", &exchange, 651)?;
    let dome = read_solid(&exchange, 450, units::Context::default())?;
    let seam = dome.brep.edges.iter().find_map(|edge| {
        let [a, b] = edge.vertices.map(|i| dome.brep.vertices[i as usize].point);
        if a[2].abs() < 1e-9 && (b[2] - 4.).abs() < 1e-9 { Some(a) }
        else if b[2].abs() < 1e-9 && (a[2] - 4.).abs() < 1e-9 { Some(b) }
        else { None }
    }).ok_or("The windowed dome needs a seam between its two rims")?;
    println!("dome-window-seam\t{:.17e}\t{:.17e}\t{:.17e}", seam[0], seam[1], seam[2]);
    observe_record("dome-window", &dome.brep)?;
    let cap = read_solid(&exchange, 556, units::Context::default())?;
    let seam = cap.brep.edges.iter().find_map(|edge| {
        let [a, b] = edge.vertices.map(|i| cap.brep.vertices[i as usize].point);
        if (a[2] + 2.5).abs() < 1e-9 { Some(b) }
        else if (b[2] + 2.5).abs() < 1e-9 { Some(a) }
        else { None }
    }).ok_or("The backtracking cone needs a seam to its tip")?;
    println!("cone-backtracking-seam\t{:.17e}\t{:.17e}\t{:.17e}", seam[0], seam[1], seam[2]);
    observe_record("cone-backtracking", &cap.brep)?;
    observe("elbow", &exchange, 335)?;
    observe("torus-outer", &exchange, 369)?;
    observe("torus-inner", &exchange, 373)?;
    let split_elbow = p21::parse(&source.replace("#314=EDGE_CURVE('',#310,#310,#312,.T.);",
        "#314=EDGE_CURVE('',#337,#337,#339,.T.);"))?;
    observe("split-elbow", &split_elbow, 335)?;
    let spline = p21::parse(include_str!("../../Step/step_spline_bands.stp"))?;
    observe("spline-v", &spline, 74)?;
    observe("spline-v-cone", &spline, 93)?;
    observe("spline-v-cone-point", &spline, 100)?;
    let rational = p21::parse(include_str!("../../Step/step_spline_seam.stp"))?;
    observe("spline-u", &rational, 1218)?;
    observe("spline-u-split", &rational, 1214)?;
    observe("spline-u-cone", &rational, 1319)?;
    for (key, id) in [("spline-restart-patch", 1525), ("spline-restart-band", 1540), ("spline-seam-touch", 1557)] {
        let result = read_solid(&rational, id, units::Context::default())?;
        let Surface::RationalSpline { u_knots, .. } = result.brep.faces[0].parameters() else {
            return Err(format!("Expected a rational spline on {key}").into());
        };
        println!("{key}-knots\t{:.17e}\t{:.17e}", u_knots[0], u_knots[u_knots.len() - 1]);
        observe_record(key, &result.brep)?;
    }
    let closed = read_solid(&rational, 1429, units::context(&rational, 1433))?;
    if !closed.notes.iter().any(|note| note.contains("end control lines made one")) {
        return Err(format!("Expected the native STEP seam repair: {:?}", closed.notes).into());
    }
    let Surface::RationalSpline { homogeneous, .. } = closed.brep.faces[1].parameters() else {
        return Err("Expected a rational closed support".into());
    };
    print!("spline-closure-ends");
    for [x, y, z, w] in homogeneous.first().into_iter().chain(homogeneous.last()).flatten() {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{w:.17e}", x / w, y / w, z / w);
    }
    println!();
    observe_record("spline-closure", &closed.brep)?;
    let wavy = p21::parse(include_str!("../../Step/step_wavy_prism.stp"))?;
    let prism = read_solid(&wavy, 434, units::context(&wavy, 437))?;
    if prism.notes.iter().any(|note| note.contains("seam edges added")) {
        return Err("The authored wavy prism seam must be retained".into());
    }
    observe_record("spline-wavy", &prism.brep)?;
    let wound = p21::parse(include_str!("../../Step/step_wound_bands.stp"))?;
    for (key, id) in [("wound-before", 152), ("wound-after", 252)] {
        let result = read_solid(&wound, id, units::context(&wound, 12))?;
        let seam = result.brep.edges.iter().find_map(|edge| {
            let [a, b] = edge.vertices.map(|i| result.brep.vertices[i as usize].point);
            if a[2].abs() < 1e-9 && b[2] > 1. { Some(b) }
            else if b[2].abs() < 1e-9 && a[2] > 1. { Some(a) }
            else { None }
        }).ok_or("The wound band needs a ruling from its base to the first helix crossing")?;
        println!("{key}-seam\t{:.17e}\t{:.17e}\t{:.17e}", seam[0], seam[1], seam[2]);
        observe_record(key, &result.brep)?;
    }
    let strips = read_solid(&wound, 474, units::context(&wound, 12))?;
    observe_record("wound-strips", &strips.brep)?;
    let toroidal = p21::parse(include_str!("../../Step/step_toroidal_seams.stp"))?;
    let context = units::context(&toroidal, 6);
    for (key, id) in [("torus-complement", 2097), ("torus-complement-two", 2100), ("torus-authored-seams", 2123)] {
        let solid = read_solid_with(&toroidal, id, context, &torus_trims::TorusTrims)?;
        if id != 2123 && !solid.notes.iter().any(|note| note.contains("outside of their loops")) {
            return Err(format!("Expected the nominal torus complement for {key}: {:?}", solid.notes).into());
        }
        let outside = solid.brep.faces.iter().find(|face| face.loops.len() > 1).ok_or("Missing torus complement")?;
        let Loop::Edges { edges } = &outside.loops[0] else { return Err("Missing torus seams".into()); };
        let [vertex, _] = solid.brep.edges[edges[0].edge as usize].vertices;
        let [x, y, z] = solid.brep.vertices[vertex as usize].point;
        println!("{key}-corner\t{x:.17e}\t{y:.17e}\t{z:.17e}");
        observe_record(key, &solid.brep)?;
    }
    for (key, id) in [
        ("spindle-band", 149), ("spindle-band-near", 249), ("horn-0", 323), ("horn-1", 423), ("horn-2", 523),
        ("horn-3", 623), ("horn-4", 723), ("horn-5", 823), ("near-horn-0", 923), ("near-horn-1", 1023), ("near-horn-2", 1123),
        ("half-torus", 1327), ("spindle-inner", 1428),
    ] {
        let record = read_solid(&toroidal, id, context)?.brep;
        observe_record(key, &record)?;
    }
    for (key, id) in [("spindle-patch-outer", 2335), ("spindle-patch-negative-major", 2337),
        ("spindle-patch-inner", 2375), ("spindle-patch-pole", 2418), ("horn-patch-pole", 2456)] {
        let record = read_solid(&toroidal, id, context)?.brep;
        if !matches!(record.faces[0].surface, Surface::PlacedRevolution { .. }) {
            return Err(format!("Expected a bounded toroidal revolution for {key}").into());
        }
        observe_record(key, &record)?;
    }
    println!("spindle-patch-mixed-branches\t{}", u8::from(read_solid(&toroidal, 2462, context).is_err()));
    let ring = read_solid(&toroidal, 2506, context)?.brep;
    observe_record("canonical-ring-patch", &ring)?;
    for (key, id) in [("signed-quarter-patch", 2559), ("hinted-quarter-patch", 2560)] {
        let record = read_solid(&toroidal, id, context)?.brep;
        if !matches!(record.faces[0].surface, Surface::PlacedRevolution { .. }) {
            return Err(format!("Expected an equivalent revolution for {key}").into());
        }
        observe_record(key, &record)?;
    }
    for (key, id, reason) in [
        ("signed-ring-patch", 2504, "no exact pcurve of a NURBS on a spline surface"),
        ("hinted-ring-patch", 2505, "no exact pcurve of a NURBS on a spline surface"),
        ("signed-half-ring", 2516, "a degenerate seam"),
        ("hinted-half-ring", 2517, "a degenerate seam"),
    ] {
        let limited = read_solid(&toroidal, id, context).err().is_some_and(|error| error.to_string().contains(reason));
        println!("{key}-native-limitation\t{}", u8::from(limited));
    }
    println!("signed-ring-offset-refused\t{}", u8::from(read_solid(&toroidal, 2522, context)
        .err().is_some_and(|error| error.to_string().contains("an OFFSET_SURFACE of a spline or swept surface"))));
    for (key, id) in [("torus-ring-slit", 2145), ("torus-tube-slit", 2165), ("torus-closed-slit", 2174)] {
        let record = read_solid(&toroidal, id, context)?.brep;
        observe_record(key, &record)?;
    }
    for (key, id) in [("revolved-circle-torus", 2214), ("revolved-circle-torus-reversed", 2215),
                      ("revolved-circle-torus-offset", 2221)] {
        let record = read_solid(&toroidal, id, context)?.brep;
        let Surface::Torus { major_radius, minor_radius, .. } = &record.faces[0].surface else {
            return Err("Expected the revolved circle to become a torus".into());
        };
        println!("{key}-support\t{major_radius:.17e}\t{minor_radius:.17e}");
        observe_record(key, &record)?;
    }
    println!("torus-off-circle-slit\t{}", u8::from(read_solid(&toroidal, 2190, context)
        .err().is_some_and(|error| error.to_string().contains("slit off its surface's seam lines"))));
    println!("torus-offset-axis\t{}", u8::from(read_solid(&toroidal, 2224, context)
          .err().is_some_and(|error| error.to_string().contains("meets its axis"))));
    let windowed = read_solid(&toroidal, 1536, context)?.brep;
    let seam = windowed.edges.iter().find_map(|edge| {
        let [a, b] = edge.vertices.map(|i| windowed.vertices[i as usize].point);
        if a[2].abs() < 1e-9 && b[2] < -1.6 { Some(a) }
        else if b[2].abs() < 1e-9 && a[2] < -1.6 { Some(b) }
        else { None }
    }).ok_or("The windowed spindle needs a seam joining its full rims")?;
    println!("spindle-window-seam\t{:.17e}\t{:.17e}\t{:.17e}", seam[0], seam[1], seam[2]);
    observe_record("spindle-window", &windowed)?;
    let aligned = p21::parse(&source.replace("#35=EDGE_CURVE('',#31,#31,#234,.T.);",
        "#35=EDGE_CURVE('',#111,#111,#112,.T.);\n#110=CARTESIAN_POINT('',(5.,0.,4.));\n#111=VERTEX_POINT('',#110);\n#112=CIRCLE('',#6,5.);"))?;
    observe("aligned", &aligned, 101)?;
    Ok(())
}

fn observe(key: &str, exchange: &p21::Exchange, id: u64) -> Result<(), Box<dyn Error>> {
    let solid = read_solid(exchange, id, units::Context::default())?;
    observe_record(key, &solid.brep)
}

fn observe_record(key: &str, record: &Brep) -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::new(&Default::default());
    let mut body = to_kernel_body(&mut kernel, record, true)?;
    let area = brep_area(&kernel, &mut body, 1e-7).map_err(|error| format!("Band area: {error:?}"))?;
    let volume = brep_volume_default(&kernel, &mut body, 1e-7)
        .map_err(|error| format!("Band volume: {error:?}"))?;
    println!("{key}\t{}\t{}\t{}\t{}\t{}\t{area:.17e}\t{volume:.17e}",
        record.vertices.len(), record.edges.len(), record.faces.len(), record.shells.len(), record.regions.len());
    let (planned, stats) = plan(record, &MeshTolerance::chord(0.015), 15.0)?;
    let (mesh, refused) = planned.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Unmeshed {key} band: {:?}, {refused:?}", stats.unmeshed).into());
    }
    super::measure_mesh(&format!("{key}-mesh"), &mesh);
    Ok(())
}
