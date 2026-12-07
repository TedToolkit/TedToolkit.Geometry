use solidcore::boolean::api_brep::piecewise_merge;
use solidcore::curve::curve::Curve;
use solidcore::curve::{hyperbola::Hyperbola, parabola::Parabola};
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::tol::USE_DEFAULT;
use solidcore::primitive::api_curves::{create_arc, create_circle, create_ellipse, create_line_segment};
use solidcore::primitive::api_primitives::{create_box, create_cylinder, create_sphere};
use solidcore::primitive::api_trim_ops::create_planar_faces;
use solidcore::sweep::api_brep::{non_manifold_rotational_sweep, non_manifold_sweep, SweepSelection};
use solidcore::topology::{brep::{p1, p2::ArenaNotifyState, p3::new_brep, p5::create_wire_edge_from_curve,
    p9::make_shell_vertex}, edge, edgeuse, shell, vertex};
use solidcore::{Brep, Kernel, Point3, Vec3};
use solidcore_ops::{Body, PointClass};
use std::error::Error;

pub(crate) const PROBES: [[f64; 3]; 8] = [[0.5, 0.5, 0.5], [3.0, 3.0, 3.0], [4.5, 2.0, 2.0],
    [5.5, 2.0, 2.0], [2.0, 2.0, 1.0], [2.0, 2.0, 3.0], [-1.0, -1.0, -1.0], [2.0, 2.0, -1.0]];

const LOWER_CASES: [&str; 16] = ["only-wire", "only-point", "cross-box", "wire-in-box", "wire-on-face", "point-in-box",
    "point-on-face", "left-cross", "left-inside", "left-point", "wire-wire", "wire-overlap", "cross-sphere", "pure-pair",
    "point-pair", "left-same-line"];

const CONIC_WIRES: [&str; 9] = ["circle-cross-line", "circle-tangent", "circle-skew", "two-circles", "same-circles",
    "circle-arc", "arc-arc", "ellipse-line", "circle-closed-transfer"];

const OPEN_CONIC_WIRES: [&str; 6] = ["parabola-cross-line", "parabola-skew", "parabola-overlap", "hyperbola-cross-line",
    "hyperbola-overlap", "parabola-hyperbola"];

pub fn run() -> Result<(), Box<dyn Error>> {
    for name in ["disjoint-sheets", "cross", "tee", "slit", "overlap", "same", "opposed", "touch",
        "outside-box", "inside-box", "through-box", "boxes-disjoint", "boxes-overlap", "boxes-touch", "multi-cross",
        "sphere-separated", "sphere-vertical-offset", "sphere-inside", "sphere-tangent", "cyl-vertical", "cyl-horizontal",
        "cyl-between", "cyl-disjoint", "cyl-two", "disk-cross", "disk-overlap"] {
        for as_sheets in [false, true] {
            if name == "multi-cross" && as_sheets {
                // The native temporary-sheet path reports a stale surface-cache face binding here.
                continue;
            }
            let mut k = Kernel::default();
            let (first, second) = operands(&mut k, name)?;
            let outcome = piecewise_merge(&mut k, first, second, as_sheets)?;
            let mode = if as_sheets { "sheets" } else { "material" };
            measure(&mut k, outcome.result, &format!("{name}-{mode}-result"))?;
            measure(&mut k, outcome.other, &format!("{name}-{mode}-imprinted"))?;
        }
    }
    for name in LOWER_CASES.into_iter().chain(CONIC_WIRES).chain(OPEN_CONIC_WIRES) {
        for as_sheets in [false, true] {
            let mut k = Kernel::default();
            let (first, second) = if OPEN_CONIC_WIRES.contains(&name) {
                open_conic_wires(&mut k, name)?
            } else if CONIC_WIRES.contains(&name) {
                conic_wires(&mut k, name)?
            } else {
                lower_operands(&mut k, name)?
            };
            let outcome = piecewise_merge(&mut k, first, second, as_sheets)?;
            let mode = if as_sheets { "sheets" } else { "material" };
            for (kind, body) in [("result", outcome.result), ("imprinted", outcome.other)] {
                let key = format!("{name}-{mode}-{kind}");
                measure_lower(&mut k, &body, &format!("{key}-lower"))?;
                measure(&mut k, body, &key)?;
            }
        }
    }
    measure_piecewise_sweeps()?;
    Ok(())
}

fn conic_wires(k: &mut Kernel, name: &str) -> solidcore::Result<(Brep, Brep)> {
    let mut first = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    let mut second = if matches!(name, "circle-closed-transfer" | "circle-arc" | "arc-arc" | "same-circles") {
        sheet(k, Point3::new(0.0, 0.0, 4.0), Vec3::X * 2.0, Vec3::Y * 2.0)?
    } else {
        new_brep(k, USE_DEFAULT, USE_DEFAULT)?
    };
    let left = match name {
        "ellipse-line" => Curve::from(create_ellipse(k, Point3::ZERO, 2.0, 1.0)?),
        "arc-arc" => Curve::from(create_arc(Point3::ZERO, 2.0, 15.0, 135.0)?),
        "circle-closed-transfer" => Curve::from(create_line_segment(Point3::new(4.0, 4.0, 0.0), Point3::new(5.0, 4.0, 0.0))?),
        _ => Curve::from(create_circle(Point3::ZERO, 2.0)?),
    };
    let right = match name {
        "circle-cross-line" | "ellipse-line" => Curve::from(create_line_segment(Point3::new(-3.0, 0.5, 0.0), Point3::new(3.0, 0.5, 0.0))?),
        "circle-tangent" => Curve::from(create_line_segment(Point3::new(-3.0, 2.0, 0.0), Point3::new(3.0, 2.0, 0.0))?),
        "circle-skew" => Curve::from(create_line_segment(Point3::new(0.0, 2.0, -1.0), Point3::new(0.0, 2.0, 1.0))?),
        "two-circles" => Curve::from(create_circle(Point3::new(2.0, 0.0, 0.0), 2.0)?),
        "circle-arc" => Curve::from(create_arc(Point3::ZERO, 2.0, 20.0, 125.0)?),
        "arc-arc" => Curve::from(create_arc(Point3::ZERO, 2.0, 80.0, 175.0)?),
        _ => Curve::from(create_circle(Point3::ZERO, 2.0)?),
    };
    let domain = left.natural_interval();
    create_wire_edge_from_curve(k, &mut first, left, domain)?;
    let domain = right.natural_interval();
    create_wire_edge_from_curve(k, &mut second, right, domain)?;
    Ok((first, second))
}

fn open_conic_wires(k: &mut Kernel, name: &str) -> solidcore::Result<(Brep, Brep)> {
    let parabola = |min, max| Curve::from(Parabola::new(Point3::ZERO, Vec3::X, Vec3::Y,
        Extent1d::from_min_max(min, max), 1.0, 3));
    let hyperbola = |min, max| Curve::from(Hyperbola::new(Point3::ZERO, Vec3::X, Vec3::Y,
        Extent1d::from_min_max(min, max), 1.0, 1.0, 3));
    let (first, second) = match name {
        "parabola-cross-line" => (parabola(-1.5, 1.5), Curve::from(create_line_segment(Point3::new(1.0, -3.0, 0.0), Point3::new(1.0, 3.0, 0.0))?)),
        "parabola-skew" => (parabola(-1.5, 1.5), Curve::from(create_line_segment(Point3::new(0.25, 1.0, -2.0), Point3::new(0.25, 1.0, 2.0))?)),
        "parabola-overlap" => (parabola(-1.5, 0.5), parabola(-0.5, 1.5)),
        "hyperbola-cross-line" => (hyperbola(-1.5, 1.5), Curve::from(create_line_segment(Point3::new(1.3, -3.0, 0.0), Point3::new(1.3, 3.0, 0.0))?)),
        "hyperbola-overlap" => (hyperbola(-1.5, 0.5), hyperbola(-0.5, 1.5)),
        "parabola-hyperbola" => (parabola(-2.7, 2.7), hyperbola(-2.6, 2.6)),
        _ => unreachable!(),
    };
    let mut a = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
    let mut b = if name.ends_with("-overlap") {
        sheet(k, Point3::new(0.0, 0.0, 4.0), Vec3::X * 2.0, Vec3::Y * 2.0)?
    } else {
        new_brep(k, USE_DEFAULT, USE_DEFAULT)?
    };
    let domain = first.natural_interval();
    create_wire_edge_from_curve(k, &mut a, first, domain)?;
    let domain = second.natural_interval();
    create_wire_edge_from_curve(k, &mut b, second, domain)?;
    Ok((a, b))
}

fn measure_piecewise_sweeps() -> Result<(), Box<dyn Error>> {
    for name in ["whole-box", "whole-sheet", "whole-wire", "whole-point", "selected-edge", "selected-point",
        "selected-sheet", "selected-box-face", "revolve-edge", "revolve-point", "revolve-sheet",
        "whole-cylinder-axis", "whole-cylinder-side", "whole-sphere-axis"] {
        let mut k = Kernel::default();
        let mut body = match name {
            "whole-box" | "selected-box-face" => create_box(&mut k, Point3::ZERO, 3.0, 4.0, 2.0)?,
            "whole-cylinder-axis" | "whole-cylinder-side" => create_cylinder(&mut k, Point3::ZERO, 1.5, 3.0)?,
            "whole-sphere-axis" => create_sphere(&mut k, Point3::ZERO, 1.5)?,
            "whole-wire" | "whole-point" => new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?,
            _ => sheet(&mut k, Point3::ZERO, Vec3::X * 3.0, Vec3::Y * 4.0)?,
        };
        if name == "whole-wire" {
            let line = Curve::from(create_line_segment(Point3::ZERO, Vec3::X * 3.0)?);
            let range = line.natural_interval();
            create_wire_edge_from_curve(&mut k, &mut body, line, range)?;
        } else if name == "whole-point" {
            let mut state = ArenaNotifyState::new(&body);
            make_shell_vertex(&mut body, None, Point3::ZERO, &mut state.env(None))?;
        }
        let faces = p1::faces(&body, None)?;
        let edges = p1::edges(&body, None)?;
        let vertices = p1::vertices(&body, None)?;
        let mut face = None;
        for id in faces {
            if name != "selected-box-face" ||
                solidcore::topology::face::p4::vertices(&body, id, None, false, None)?.into_iter()
                    .all(|vertex| vertex::point(&body, vertex).is_ok_and(|point| point.z == 2.0)) {
                face = Some(id);
                break;
            }
        }
        let mut edge = None;
        for id in edges {
            let start = edge::vertex(&body, id)?.ok_or("missing edge vertex")?;
            let end = edge::other_vertex(&body, id, Some(start))?.ok_or("missing edge end")?;
            if [start, end].into_iter().all(|id| vertex::point(&body, id).is_ok_and(|point| point.y == 0.0)) {
                edge = Some(id);
                break;
            }
        }
        let face = [face];
        let edge = [edge];
        let vertex = [vertices.into_iter().find(|&id| vertex::point(&body, id).is_ok_and(|point| point.x == 3.0 && point.y == 0.0))];
        let selection = match name {
            "selected-sheet" | "selected-box-face" | "revolve-sheet" => SweepSelection { faces: Some(&face), ..SweepSelection::default() },
            "selected-edge" | "revolve-edge" => SweepSelection { edges: Some(&edge), ..SweepSelection::default() },
            "selected-point" | "revolve-point" => SweepSelection { vertices: Some(&vertex), ..SweepSelection::default() },
            _ => SweepSelection::default(),
        };
        let outcome = if name.starts_with("revolve-") {
            non_manifold_rotational_sweep(&mut k, &mut body, None, Point3::ZERO, Vec3::Y, 60.0, true, true, selection)
        } else {
            let direction = if name.ends_with("-side") { Vec3::X } else { Vec3::Z };
            non_manifold_sweep(&mut k, &mut body, None, direction, 4.0, true, true, selection)
        };
        if outcome.is_ok() {
            measure(&mut k, body, &format!("piecewise-sweep-{name}"))?;
        } else {
            println!("piecewise-sweep-{name}\t-1");
        }
    }
    Ok(())
}

fn compare_position(a: &Point3, b: &Point3) -> std::cmp::Ordering {
    a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)).then(a.z.total_cmp(&b.z))
}

fn measure_lower(k: &mut Kernel, b: &Brep, name: &str) -> Result<(), Box<dyn Error>> {
    let mut entries = Vec::new();
    for id in b.shells().ids() {
        let region = edgeuse::p1::shell_region(b, id)?.ok_or("shell has no region")?;
        let owner = if Some(region) == b.infinite_region() { 0 } else if b.region(region)?.is_void() == 0 { 1 } else { 2 };
        for wire in shell::wire_edges(k, b, id)? {
            let start = edge::vertex(b, wire)?.ok_or("wire has no vertex")?;
            let end = edge::other_vertex(b, wire, Some(start))?.ok_or("wire has no second vertex")?;
            let mut points = [vertex::point(b, start)?, vertex::point(b, end)?];
            points.sort_by(compare_position);
            entries.push((1, owner, points[0], points[1]));
        }
        if let Some(vertex) = b.shell(id)?.vertex(b)? {
            let point = vertex::point(b, vertex)?;
            entries.push((0, owner, point, point));
        }
    }
    entries.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.cmp(&b.1)).then(compare_position(&a.2, &b.2)).then(compare_position(&a.3, &b.3)));
    print!("{name}\t{}", entries.len());
    for (kind, owner, a, b) in entries {
        print!("\t{kind}\t{owner}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}", a.x, a.y, a.z, b.x, b.y, b.z);
    }
    println!();
    Ok(())
}

fn measure(k: &mut Kernel, b: Brep, name: &str) -> Result<(), Box<dyn Error>> {
    let faces = p1::faces(&b, None)?.len();
    let edges = p1::edges(&b, None)?;
    let vertices = p1::vertices(&b, None)?;
    let regions = b.regions().ids().count();
    let shells = b.shells().ids().count();
    let mut wires = std::collections::HashSet::new();
    for id in b.shells().ids() {
        wires.extend(shell::wire_edges(k, &b, id)?);
    }
    let mut radial = [0_usize; 5];
    for id in &edges {
        // Native wires have paired edgeuses without any incident face.
        let uses = if wires.contains(id) { 0 } else { edge::edgeuses(&b, *id, None, None)?.len() / 2 };
        radial[uses.min(4)] += 1;
    }
    let mut vertex_sites = vertices.iter().map(|&id| vertex::point(&b, id)).collect::<solidcore::Result<Vec<_>>>()?;
    vertex_sites.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)).then(a.z.total_cmp(&b.z)));
    let mut portable_copy = b.clone_standing_for_self()?;
    let portable = solidcore_convert::brep::to_record(k, &mut portable_copy).is_ok_and(|(record, _)| record.validate().is_ok());
    let body = Body::from_kernel(b);
    print!("{name}\t{faces}\t{}\t{}\t{regions}\t{shells}\t{:.17}\t{:.17}\t{}",
        edges.len(), vertices.len(), body.area(1e-8)?, body.volume(1e-8)?, u8::from(portable));
    for count in radial {
        print!("\t{count}");
    }
    for point in PROBES {
        let status = match body.classify_point(point) {
            Ok(PointClass::Outside) => 0, Ok(PointClass::Inside) => 1, Ok(PointClass::OnBoundary) => 2, Err(_) => -1,
        };
        print!("\t{status}");
    }
    for point in vertex_sites {
        print!("\t{:.17}\t{:.17}\t{:.17}", point.x, point.y, point.z);
    }
    println!();
    Ok(())
}

fn operands(k: &mut Kernel, name: &str) -> solidcore::Result<(Brep, Brep)> {
    if name.starts_with("sphere-") || name.starts_with("cyl-") || name.starts_with("disk-") {
        return curved_operands(k, name);
    }
    let a = if name.ends_with("-box") || name.starts_with("boxes-") {
        create_box(k, Point3::ZERO, 4.0, 4.0, 4.0)?
    } else {
        sheet(k, Point3::ZERO, Vec3::X * 4.0, Vec3::Y * 4.0)?
    };
    let b = match name {
        "disjoint-sheets" => sheet(k, Point3::new(5.0, 0.0, 0.0), Vec3::X * 4.0, Vec3::Y * 4.0)?,
        "cross" => sheet(k, Point3::new(2.0, 0.0, -2.0), Vec3::Y * 4.0, Vec3::Z * 4.0)?,
        "tee" => sheet(k, Point3::new(2.0, 0.0, 0.0), Vec3::Y * 4.0, Vec3::Z * 4.0)?,
        "slit" => sheet(k, Point3::new(2.0, 1.0, 0.0), Vec3::Y * 2.0, Vec3::Z * 3.0)?,
        "overlap" => sheet(k, Point3::new(2.0, 2.0, 0.0), Vec3::X * 4.0, Vec3::Y * 4.0)?,
        "same" => sheet(k, Point3::ZERO, Vec3::X * 4.0, Vec3::Y * 4.0)?,
        "opposed" => sheet(k, Point3::ZERO, Vec3::Y * 4.0, Vec3::X * 4.0)?,
        "touch" => sheet(k, Point3::new(4.0, 0.0, 0.0), Vec3::X * 4.0, Vec3::Y * 4.0)?,
        "outside-box" => sheet(k, Point3::new(0.0, 0.0, 5.0), Vec3::X * 4.0, Vec3::Y * 4.0)?,
        "inside-box" => sheet(k, Point3::new(1.0, 1.0, 2.0), Vec3::X * 2.0, Vec3::Y * 2.0)?,
        "through-box" => sheet(k, Point3::new(-1.0, -1.0, 2.0), Vec3::X * 6.0, Vec3::Y * 6.0)?,
        "boxes-disjoint" => create_box(k, Point3::new(5.0, 1.0, 1.0), 4.0, 4.0, 4.0)?,
        "boxes-overlap" => create_box(k, Point3::new(2.0, 2.0, 2.0), 4.0, 4.0, 4.0)?,
        "boxes-touch" => create_box(k, Point3::new(4.0, 0.0, 0.0), 4.0, 4.0, 4.0)?,
        "multi-cross" => create_box(k, Point3::new(1.0, 1.0, -2.0), 2.0, 2.0, 4.0)?,
        _ => unreachable!(),
    };
    Ok((a, b))
}

fn lower_operands(k: &mut Kernel, name: &str) -> solidcore::Result<(Brep, Brep)> {
    fn wire(k: &mut Kernel, body: &mut Brep, start: Point3, end: Point3) -> solidcore::Result<()> {
        let curve = Curve::from(create_line_segment(start, end)?);
        let interval = curve.natural_interval();
        create_wire_edge_from_curve(k, body, curve, interval).map(drop)
    }

    fn point(body: &mut Brep, site: Point3) -> solidcore::Result<()> {
        let mut state = ArenaNotifyState::new(body);
        make_shell_vertex(body, None, site, &mut state.env(None)).map(drop)
    }

    let mut first = match name {
        "left-cross" | "left-inside" | "left-point" | "pure-pair" | "point-pair" => new_brep(k, USE_DEFAULT, USE_DEFAULT)?,
        "cross-sphere" => create_sphere(k, Point3::ZERO, 1.5)?,
        _ => create_box(k, Point3::ZERO, 4.0, 4.0, 4.0)?,
    };
    let mut second = match name {
        "only-wire" | "only-point" | "pure-pair" | "point-pair" => new_brep(k, USE_DEFAULT, USE_DEFAULT)?,
        "left-cross" | "left-inside" | "left-point" => create_box(k, Point3::ZERO, 4.0, 4.0, 4.0)?,
        _ => sheet(k, Point3::new(0.0, 0.0, 8.0), Vec3::X * 2.0, Vec3::Y * 2.0)?,
    };
    match name {
        "only-wire" | "cross-box" => wire(k, &mut second, Point3::new(-1.0, 2.0, 2.0), Point3::new(5.0, 2.0, 2.0))?,
        "wire-in-box" => wire(k, &mut second, Point3::new(1.0, 2.0, 2.0), Point3::new(3.0, 2.0, 2.0))?,
        "wire-on-face" => wire(k, &mut second, Point3::new(1.0, 1.0, 0.0), Point3::new(3.0, 1.0, 0.0))?,
        "only-point" | "point-on-face" => point(&mut second, Point3::new(2.0, 2.0, 0.0))?,
        "point-in-box" => point(&mut second, Point3::new(2.0, 2.0, 2.0))?,
        "left-cross" => wire(k, &mut first, Point3::new(-1.0, 2.0, 2.0), Point3::new(5.0, 2.0, 2.0))?,
        "left-inside" => wire(k, &mut first, Point3::new(1.0, 2.0, 2.0), Point3::new(3.0, 2.0, 2.0))?,
        "left-point" => point(&mut first, Point3::new(2.0, 2.0, 2.0))?,
        "wire-wire" | "pure-pair" => {
            wire(k, &mut first, Point3::new(0.0, 0.0, 6.0), Point3::new(4.0, 0.0, 6.0))?;
            wire(k, &mut second, Point3::new(2.0, -1.0, 6.0), Point3::new(2.0, 1.0, 6.0))?;
        }
        "wire-overlap" | "left-same-line" => {
            wire(k, &mut first, Point3::new(0.0, 0.0, 6.0), Point3::new(4.0, 0.0, 6.0))?;
            let x = if name == "wire-overlap" { 6.0 } else { 4.0 };
            wire(k, &mut second, Point3::new(2.0, 0.0, 6.0), Point3::new(x, 0.0, 6.0))?;
        }
        "cross-sphere" => wire(k, &mut second, Point3::new(-2.0, 0.5, 0.0), Point3::new(2.0, 0.5, 0.0))?,
        "point-pair" => {
            point(&mut first, Point3::ZERO)?;
            point(&mut second, Point3::ZERO)?;
        }
        _ => unreachable!(),
    }
    Ok((first, second))
}

fn curved_operands(k: &mut Kernel, name: &str) -> solidcore::Result<(Brep, Brep)> {
    let first = if name.starts_with("sphere-") {
        create_sphere(k, Point3::ZERO, 1.5)?
    } else if name.starts_with("cyl-") {
        create_cylinder(k, Point3::ZERO, 1.5, 3.0)?
    } else {
        disk(k, Point3::ZERO)?
    };
    let second = match name {
        "sphere-separated" => create_sphere(k, Point3::new(4.0, 0.0, 0.0), 1.0)?,
        "sphere-vertical-offset" => sheet(k, Point3::new(-2.0, 0.5, -2.0), Vec3::X * 4.0, Vec3::Z * 4.0)?,
        "sphere-inside" => sheet(k, Point3::new(-0.5, -0.5, 0.0), Vec3::X, Vec3::Y)?,
        "sphere-tangent" => sheet(k, Point3::new(-2.0, -2.0, 1.5), Vec3::X * 4.0, Vec3::Y * 4.0)?,
        "cyl-vertical" => sheet(k, Point3::new(-2.0, 0.5, -1.0), Vec3::X * 4.0, Vec3::Z * 5.0)?,
        "cyl-horizontal" => sheet(k, Point3::new(-2.0, -2.0, 1.0), Vec3::X * 4.0, Vec3::Y * 4.0)?,
        "cyl-between" => sheet(k, Point3::new(-2.0, 0.5, 0.5), Vec3::X * 4.0, Vec3::Z * 2.0)?,
        "cyl-disjoint" => create_box(k, Point3::new(3.0, 0.0, 0.0), 1.0, 1.0, 1.0)?,
        "cyl-two" => create_cylinder(k, Point3::new(0.7, 0.4, 1.0), 1.0, 3.0)?,
        "disk-cross" => sheet(k, Point3::new(-2.0, 0.5, -2.0), Vec3::X * 4.0, Vec3::Z * 4.0)?,
        "disk-overlap" => disk(k, Point3::new(1.0, 0.0, 0.0))?,
        _ => unreachable!(),
    };
    Ok((first, second))
}

fn disk(k: &mut Kernel, center: Point3) -> solidcore::Result<Brep> {
    create_planar_faces(k, &[Curve::from(create_circle(center, 1.5)?)])
}

fn sheet(k: &mut Kernel, p: Point3, u: Vec3, v: Vec3) -> solidcore::Result<Brep> {
    let points = [p, p + u, p + u + v, p + v];
    let edges = (0..4).map(|i| create_line_segment(points[i], points[(i + 1) % 4]).map(Curve::from))
        .collect::<solidcore::Result<Vec<_>>>()?;
    create_planar_faces(k, &edges)
}
