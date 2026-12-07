use solidcore::{Kernel, Point2, Point3, primitive::api_primitives::{create_box, create_planar_circle}};
use solidcore::boolean::api_brep::boolean_difference;
use solidcore::geom::attribute::{AttributeStore, ObjectKey};
use solidcore::mass::integrator::properties::{PropertyAttributes, brep_area, brep_volume};
use solidcore::geom::tol::USE_DEFAULT;
use solidcore::curve::{curve::{Curve, CurveKind}, curve::p2::COMPOSITE_CURVE_TYPE};
use solidcore::primitive::api_curves::create_line_segment;
use solidcore::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use solidcore::surface::surface::p2::{CYLINDER_TYPE, Surface};
use solidcore::topology::{
    brep::{p2::ArenaNotifyState, p3::new_brep, p5::create_wire_edge_from_curve, p9::make_shell_vertex},
    brep_data::{BrepData, Keyed}, brep_data_write::{AttributeTable, bspline_surface_part, write_curve_to_db},
    database_io::{DatabaseWriter, FileType}, edge, vertex,
};
use solidcore_ops::{Body, make_box, make_cylinder};

use super::row;

pub(super) fn reopen() -> Result<(), Box<dyn std::error::Error>> {
    use std::io::Read;

    let k = Kernel::default();
    let mut bytes = Vec::new();
    std::io::stdin().read_to_end(&mut bytes)?;
    let body = match std::env::args().nth(2).as_deref() {
        Some("0") => Body::from_smb(bytes, true)?,
        Some("1") => Body::from_smb(bytes, false)?,
        Some("2") => {
            let mut swapped = BrepData::read_from_file(&k, bytes, FileType::ByteSwap)?;
            Body::from_smb(swapped.write_to_file_with_nurbs(&k, FileType::Binary)?, false)?
        }
        _ => return Err("Invalid legacy file encoding".into()),
    };
    let mut b = body.kernel();
    let faces = b.faces().ids().count();
    let store = AttributeStore::default();
    let attrs = PropertyAttributes { store: &store, key_of: &|_| ObjectKey(0) };
    let volume = if faces == 0 { 0. } else { brep_volume(&k, &mut b, 1e-8, &attrs)? };
    let area = if faces == 0 { 0. } else { brep_area(&k, &mut b, 1e-8)? };
    let mut values = vec![volume, area, b.vertices().ids().count() as f64, b.edges().ids().count() as f64,
        faces as f64, b.shells().ids().count() as f64, b.regions().ids().count() as f64];
    if faces == 0 {
        if let Some(e) = b.edges().ids().next() {
            let (a, c) = edge::start_end_vertices(&b, e)?;
            let a = vertex::point(&b, a.ok_or("Missing wire start")?)?;
            let c = vertex::point(&b, c.ok_or("Missing wire end")?)?;
            values.extend([a.x, a.y, a.z, c.x, c.y, c.z]);
        }
    }
    let fields: Vec<_> = values.iter().map(f64::to_string).collect();
    println!("{}", fields.join("\t"));
    Ok(())
}

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut k = Kernel::default();
    let host = create_box(&mut k, Point3::ZERO, 10., 12., 14.)?;
    let insert = create_box(&mut k, Point3::new(2., 3., 4.), 4., 5., 6.)?;
    let cavity = Body::from_kernel(boolean_difference(&mut k, host, insert)?);
    let trim_source = make_box([1., -2., 3.], [4., 6., 8.])?;
    capture_pre33(&mut k, &trim_source)?;
    let original = String::from_utf8(trim_source.to_smb(true)?)?;
    let curve_start = original.find("0 - UV-Curve:\n").unwrap();
    let curve_end = original.find("1 - UV-Curve:\n").unwrap();
    let curve = &original[curve_start..curve_end];
    let tail = "0e0 0e0\n6e0 0e0\n0e0\n0e0\n6e0\n6e0\n";
    assert!(curve.ends_with(tail));
    for (name, changed, retained_gap) in [
        ("shifted-trim", curve.replace("1 Number of Control Points", "2 Number of Control Points")
            .replace("1 Degree", "2 Degree")
            .replace(tail, "0e0 0e0\n3e0 2e-3\n6e0 0e0\n0e0\n0e0\n0e0\n6e0\n6e0\n6e0\n"), 1e-3),
        ("shifted-end", curve.replace(tail, "0e0 1e-3\n6e0 1e-3\n0e0\n0e0\n6e0\n6e0\n"), 0.),
    ] {
        let shifted = original.replacen(curve, &changed, 1).into_bytes();
        let dirty = Body::from_smb(shifted.clone(), true)?;
        let dirty_kernel = dirty.kernel();
        record_file(&format!("{name}-file"), &shifted)?;
        let max_edge = dirty_kernel.edges().iter().map(|(_, e)| e.tolerance).fold(0., f64::max);
        let max_vertex = dirty_kernel.vertices().iter().map(|(_, v)| v.tolerance).fold(0., f64::max);
        row(name, vec![max_edge, max_vertex, retained_gap]);
    }

    for (name, body) in [
        ("box", trim_source),
        ("cylinder", make_cylinder([0., 0., 0.], 3., 5.)?),
        ("sheet", Body::from_kernel(create_planar_circle(&mut k, Point3::ZERO, 2.)?)),
        ("cavity", cavity),
    ] {
        for ascii in [true, false] {
            let bytes = body.to_smb(ascii)?;
            let read = Body::from_smb(bytes.clone(), ascii)?;
            let (record, _) = read.to_record()?;
            let mut kernel = read.kernel();
            let store = AttributeStore::default();
            let attrs = PropertyAttributes { store: &store, key_of: &|_| ObjectKey(0) };
            let volume = if name == "sheet" { 0. } else { brep_volume(&k, &mut kernel, 1e-8, &attrs)? };
            let area = brep_area(&k, &mut kernel, 1e-8)?;
            let suffix = if ascii { "ascii" } else { "binary" };
            record_file(&format!("{name}-{suffix}-file"), &bytes)?;
            if name == "box" && !ascii {
                let mut data = BrepData::read_from_file(&k, bytes, FileType::Binary)?;
                let swapped = data.write_to_file_with_nurbs(&k, FileType::ByteSwap)?;
                let reread = BrepData::read_from_file(&k, swapped.clone(), FileType::ByteSwap)?;
                assert_eq!((reread.edges.len(), reread.faces.len()), (12, 6));
                record_file("box-big-file", &swapped)?;
            }
            println!("{name}-{suffix}-reference\t{}", serde_json::to_string(&record)?);
            row(&format!("{name}-{suffix}"), vec![volume, area,
                kernel.vertices().ids().count() as f64, kernel.edges().ids().count() as f64, kernel.faces().ids().count() as f64]);
        }
    }

    let mut lower = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
    let line = Curve::from(create_line_segment(Point3::new(-1., 2., 3.), Point3::new(4., 2., 3.))?);
    let interval = line.natural_interval();
    create_wire_edge_from_curve(&mut k, &mut lower, line, interval)?;
    let mut state = ArenaNotifyState::new(&lower);
    make_shell_vertex(&mut lower, None, Point3::new(9., -3., 8.), &mut state.env(None))?;
    let lower = Body::from_kernel(lower);
    capture_old_composite(&k, &lower)?;
    for ascii in [true, false] {
        let bytes = lower.to_smb(ascii)?;
        let read = Body::from_smb(bytes.clone(), ascii)?;
        let body = read.kernel();
        let e = body.edges().ids().next().unwrap();
        let (a, b) = edge::start_end_vertices(&body, e)?;
        let a = vertex::point(&body, a.unwrap())?;
        let b = vertex::point(&body, b.unwrap())?;
        let key = if ascii { "lower-ascii" } else { "lower-binary" };
        record_file(&format!("{key}-file"), &bytes)?;
        row(key, vec![body.vertices().ids().count() as f64, body.edges().ids().count() as f64,
            body.shells().ids().count() as f64, a.x, a.y, a.z, b.x, b.y, b.z]);
    }
    Ok(())
}

fn capture_pre33(k: &mut Kernel, box_body: &Body) -> Result<(), Box<dyn std::error::Error>> {
    let raw_box = box_body.to_smb(false)?;
    for (version, encoding, name) in [
        (30, FileType::Ascii, "old-30-ascii"),
        (31, FileType::Binary, "old-31-binary"),
        (32, FileType::ByteSwap, "old-32-big"),
    ] {
        let mut data = BrepData::read_from_file(k, raw_box.clone(), FileType::Binary)?;
        let bytes = old_file(&mut data, version, encoding)?;
        let b = if encoding == FileType::ByteSwap {
            let mut swapped = BrepData::read_from_file(k, bytes.clone(), encoding)?;
            Body::from_smb(old_file(&mut swapped, version, FileType::Binary)?, false)?
        } else {
            Body::from_smb(bytes.clone(), encoding == FileType::Ascii)?
        };
        let mut b = b.kernel();
        let store = AttributeStore::default();
        let attrs = PropertyAttributes { store: &store, key_of: &|_| ObjectKey(0) };
        let volume = brep_volume(k, &mut b, 1e-8, &attrs)?;
        let area = brep_area(k, &mut b, 1e-8)?;
        row(name, vec![volume, area, b.vertices().ids().count() as f64,
            b.edges().ids().count() as f64, b.faces().ids().count() as f64]);
        record_file(&format!("{name}-file"), &bytes)?;
    }

    let base = Body::from_kernel(create_planar_circle(k, Point3::ZERO, 2.)?).to_smb(false)?;
    let raised = Body::from_kernel(create_planar_circle(k, Point3::new(0., 0., 2.), 2.)?).to_smb(false)?;
    for (version, encoding, name) in [
        (30, FileType::Ascii, "old-offset-30-ascii"),
        (32, FileType::Binary, "old-offset-32-binary"),
    ] {
        let mut supports = BrepData::read_from_file(k, base.clone(), FileType::Binary)?.surfaces;
        let mut data = BrepData::read_from_file(k, raised.clone(), FileType::Binary)?;
        let plane = supports.pop().ok_or("Missing base plane")?.object;
        data.surfaces[0].object = OffsetSurface::new(k, 2., plane, true, SS_UNKNOWN)?.into();
        let bytes = old_file(&mut data, version, encoding)?;
        let parsed = BrepData::read_from_file(k, bytes.clone(), encoding)?;
        let uv = Point2::new(0., 0.);
        let point = parsed.surfaces[0].object.evaluate_point(k, uv)?;
        let body = Body::from_smb(bytes.clone(), encoding == FileType::Ascii)?;
        let mut body = body.kernel();
        row(name, vec![uv.x, uv.y, point.x, point.y, point.z, brep_area(k, &mut body, 1e-8)?]);
        record_file(&format!("{name}-file"), &bytes)?;
    }
    capture_old_curved_offset(k)?;
    Ok(())
}

fn capture_old_curved_offset(k: &Kernel) -> Result<(), Box<dyn std::error::Error>> {
    let read_cylinder = |r| -> Result<BrepData, Box<dyn std::error::Error>> {
        let bytes = make_cylinder([0., 0., 0.], r, 5.)?.to_smb(false)?;
        Ok(BrepData::read_from_file(k, bytes, FileType::Binary)?)
    };
    let base = read_cylinder(2.)?;
    let mut target = read_cylinder(3.)?;
    let support = base.surfaces.into_iter().find(|surface| surface.object.type_code() == CYLINDER_TYPE)
        .ok_or("Missing base cylinder")?.object;
    let face = target.faces.iter().position(|face| target.surfaces[face.surface as usize].object.type_code() == CYLINDER_TYPE)
        .ok_or("Missing target cylinder face")?;
    let surface = target.faces[face].surface as usize;
    let domain = target.faces[face].uv_domain;
    // The native circumferential parameter is scaled by the cylinder radius.
    let mut spline = bspline_surface_part(&support)?.ok_or("Missing cylinder spline")?.into_owned();
    spline.reparameterize(&domain)?;
    let spline = Surface::from(spline);
    let candidate: Surface = OffsetSurface::new(k, 1., spline.clone(), true, SS_UNKNOWN)?.into();
    let point = candidate.evaluate_point(k, domain.mid())?;
    target.surfaces[surface].object = if point.x.hypot(point.y) > 2. { candidate }
        else { OffsetSurface::new(k, -1., spline, true, SS_UNKNOWN)?.into() };
    let bytes = old_file(&mut target, 32, FileType::Binary)?;
    let parsed = BrepData::read_from_file(k, bytes.clone(), FileType::Binary)?;
    let lo = domain.min();
    let hi = domain.max();
    let mut expected = vec![face as f64];
    for (s, t) in [(0., 0.), (0.125, 0.35), (0.5, 0.5), (0.875, 0.74), (1., 1.)] {
        let uv = Point2::new(lo.x + s * (hi.x - lo.x), lo.y + t * (hi.y - lo.y));
        let point = parsed.surfaces[surface].object.evaluate_point(k, uv)?;
        assert!((point.x.hypot(point.y) - 3.).abs() < 1e-9);
        expected.extend([uv.x, uv.y, point.x, point.y, point.z]);
    }
    row("old-curved-offset", expected);
    record_file("old-curved-offset-file", &bytes)
}

fn capture_old_composite(k: &Kernel, wire: &Body) -> Result<(), Box<dyn std::error::Error>> {
    let version = 32;
    let mut data = BrepData::read_from_file(k, wire.to_smb(false)?, FileType::Binary)?;
    assert_eq!(data.curves_3d.len(), 1);
    data.edges[0].interval.set_min_max(0., 2.)?;
    let original = String::from_utf8(old_file(&mut data, version, FileType::Ascii)?)?;
    let start = original.find("0 - 3D-Curve\n").ok_or("Missing curve label")? + "0 - 3D-Curve\n".len();
    let end = original[start..].find("\n//Surface Data\n").ok_or("Missing surface section")? + start;
    let mut composite = DatabaseWriter::open_for_write(FileType::Ascii);
    composite.write_type(COMPOSITE_CURVE_TYPE, None);
    composite.out_str("2 3 0\n");
    let store = AttributeStore::default();
    let mut attrs = AttributeTable { store: &store, all: &mut Vec::new(), map: &mut Default::default() };
    for (a, b, header) in [(-1., 1., "1 0.125 0.25\n"), (4., 1., "0 0.5 0.75\n")] {
        let line = create_line_segment(Point3::new(a, 2., 3.), Point3::new(b, 2., 3.))?;
        composite.out_str(header);
        write_curve_to_db(&Keyed { key: ObjectKey(0), object: line.into() }, version, &mut attrs, &mut composite, false)?;
    }
    let mut bytes = original.as_bytes()[..start].to_vec();
    bytes.extend(composite.into_bytes());
    bytes.extend(&original.as_bytes()[end..]);
    let decoded = BrepData::read_from_file(k, bytes.clone(), FileType::Ascii)?;
    let CurveKind::Composite(curve) = decoded.curves_3d[0].object.kind() else { return Err("Missing composite".into()); };
    let interval = curve.natural_interval();
    let mut expected = vec![interval.min(), interval.max()];
    for segment in curve.segments() {
        expected.extend([if segment.same_sense { 1. } else { 0. }, segment.gap_end]);
        let range = segment.curve.natural_interval();
        for t in if segment.same_sense { [range.min(), range.max()] } else { [range.max(), range.min()] } {
            let p = segment.curve.evaluate_point(k, t)?;
            expected.extend([p.x, p.y, p.z]);
        }
    }
    assert_eq!(decoded.edges[0].interval, interval);
    row("old-composite", expected);
    record_file("old-composite-file", &bytes)
}

fn old_file(data: &mut BrepData, version: u64, encoding: FileType) -> solidcore::Result<Vec<u8>> {
    let mut db = DatabaseWriter::open_for_write(encoding).with_round_trip_doubles(true);
    if version > 30 {
        if encoding == FileType::Ascii {
            db.out_str("Version ").out_u64(version).out_str("\n");
        } else {
            db.write_char(b'V');
            db.write_long(version as i64);
        }
    }
    let store = AttributeStore::default();
    let mut attrs = AttributeTable { store: &store, all: &mut Vec::new(), map: &mut Default::default() };
    data.write_to_db(version, &mut attrs, &mut db, false)?;
    Ok(db.into_bytes())
}

fn record_file(key: &str, bytes: &[u8]) -> Result<(), Box<dyn std::error::Error>> {
    use std::fmt::Write;
    let mut hex = String::with_capacity(bytes.len() * 2);
    for byte in bytes { write!(hex, "{byte:02x}")?; }
    println!("{key}\t{}", serde_json::to_string(&hex)?);
    Ok(())
}
