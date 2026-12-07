// Replays distances and the round input of fill_hole from the pinned blend_setback module.
use crate::tangent_end_round::find_edge;
use solidcore::{
    Kernel,
    blend::{
        blend_setback::{Edge, Face, FaceKind, Fill, Round, certified_scale, containment, distances, fill_hole},
        fillet_executive::session::FilletSession,
        fillet_section::section::GN_THUMBWEIGHT_EQUAL_AREA,
        fillet_solver::p1::FilletSurfaceGeneratorType,
    },
    kernel::UpstreamFixes,
    mass::integrator::properties::{brep_area, brep_volume_default},
    math::{Point2, Point3, Vec3},
    nurbs::{
        b_spline_curve::KnotType,
        b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType},
        b_spline_surface_n_lib::p2::EvaluateFlags,
    },
    primitive::api_primitives::create_box,
    surface::{
        procedural_blend::{BlendRef, convert::{corner_rebuild, corner_to_record},
            record::{CornerRecord, NurbsSurfaceRecord, SetbackCornerRecord, SupportRecord}},
        surface::Surface,
    },
    topology::{brep::validation::{CheckLevel, check_brep}, face, loopuse},
};
use std::error::Error;

pub(super) fn scale_fixture() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe_scale().map_err(|error| error.to_string()))?
        .join().map_err(|_| "setback scale probe panicked")??;
    Ok(())
}

// The six corners and one concave variation from blend_setback/scale.rs.
fn observe_scale() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let mixed = [2., 3., 4.];
    let nominal = [4.5, 4.75, 6.];
    for (name, radii, stations, max, want, concave) in [
        ("unequal", mixed, nominal, None, 1.056, false),
        ("half-size", [1., 1.5, 2.], [2.25, 2.375, 3.], None, 1.056, false),
        ("room-limited", mixed, [4.5, 4.75, 4.5], Some([20., 20., 4.5]), 1.046, false),
        ("same-station", mixed, [4.25; 3], None, 1.110, false),
        ("certifies-first", [5.; 3], [8.; 3], None, 1., false),
        ("blocked", mixed, nominal, Some(nominal), 0., false),
        ("concave", [1., 1.5, 2.], [2.25, 2.375, 3.], None, 1.056, true),
    ] {
        let axes = axes();
        let faces = axes.map(|axis| Face::plane(Point3::ZERO, axis * if concave { 1. } else { -1. }));
        let edges = core::array::from_fn::<_, 3, _>(|i| Edge {
            away: axes[i], radius: radii[i], faces: [(i + 1) % 3, (i + 2) % 3],
        });
        let value = certified_scale(&k, &faces, &edges, &stations, max.as_ref().map(<[_; 3]>::as_slice))
            .map_err(|error| format!("{name} scale: {error:?}"))?;
        if value.scale != want || value.reason.is_some() != (want == 0.) {
            return Err(format!("{name}: unexpected scale {value:?}").into());
        }
        println!("{name}\t{:.17e}\t{}\t{}\t{}\t{}\t{}\t{}", value.scale, value.attempts, value.solves,
            value.qp_rows_built, value.qp_peak_rows_held, value.qp_steps, u8::from(value.reason.is_some()));
    }
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let body = executive_box(&mut k, mixed, None, false)?;
    let mut stations = [None; 3];
    for &id in body.face_list() {
        let Some(surface) = face::surface(&body, id)? else { continue };
        if !matches!(surface.procedural_blend(), Some(BlendRef::Corner { .. })) {
            continue;
        }
        let CornerRecord::Setback(record) = corner_to_record(&k, surface)? else { continue };
        if record.patch >= 3 {
            continue;
        }
        let a = surface.evaluate_point(&k, Point2::new(0., 0.))?;
        let b = surface.evaluate_point(&k, Point2::new(0., 1.))?;
        let delta = b - a;
        let axis = [delta.x, delta.y, delta.z].iter().position(|d| d.abs() < 1e-9)
            .ok_or("missing automatic axial station")?;
        if stations[axis].replace([a.x, a.y, a.z][axis]).is_some() {
            return Err("repeated automatic axial station".into());
        }
    }
    let [Some(x), Some(y), Some(z)] = stations else { return Err("incomplete automatic setback".into()) };
    println!("executive\t{x:.17e}\t{y:.17e}\t{z:.17e}\t{}\t{}\t{}", body.vertices().ids().count(),
        body.edge_list().len(), body.face_list().len());
    Ok(())
}

pub fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe().map_err(|error| error.to_string()))?
        .join().map_err(|_| "setback probe panicked")??;
    Ok(())
}

pub(super) fn graph_fixture() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe_graph().map_err(|error| error.to_string()))?
        .join().map_err(|_| "setback graph probe panicked")??;
    Ok(())
}

pub(super) fn solid_fixture() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe_solids().map_err(|error| error.to_string()))?
        .join().map_err(|_| "setback solid probe panicked")??;
    Ok(())
}

pub(super) fn definition_fixture() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe_definition().map_err(|error| error.to_string()))?
        .join().map_err(|_| "setback definition probe panicked")??;
    Ok(())
}

fn observe_definition() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let body = executive_box(&mut k, [2.; 3], Some(6.), false)?;
    let mut fill = None;
    for &id in body.face_list() {
        let Some(surface) = face::surface(&body, id)? else { continue };
        if !matches!(surface.procedural_blend(), Some(BlendRef::Corner { .. })) {
            continue;
        }
        let CornerRecord::Setback(record) = corner_to_record(&k, surface)? else { continue };
        emit_record_net(&format!("patch-{}", record.patch), &record.net);
        if record.patch == 0 {
            fill = Some(record);
        }
    }
    let fill = fill.ok_or("missing native setback definition")?;
    println!("fill\t{}\t{:.17e}\t{}\t{:.17e}\t{}", fill.order, fill.tol, u8::from(fill.convex), fill.containment, fill.faces.len());
    print!("planes");
    for plane in &fill.faces {
        if plane.quadric.is_some() {
            return Err("expected planar support".into());
        }
        for value in plane.point.iter().chain(&plane.normal) {
            print!("\t{value:.17e}");
        }
    }
    println!();
    for (i, round) in fill.rounds.iter().enumerate() {
        let net = match &round.surface {
            SupportRecord::Nurbs { form, .. } => form,
            SupportRecord::Blend(blend) => &blend.net,
        };
        println!("round-{i}-settings\t{}\t{:.17e}\t{}", u8::from(round.along_u), round.end, u8::from(round.corner_above));
        emit_record_net(&format!("round-{i}"), net);
    }
    let can_rebuild = |record: SetbackCornerRecord| corner_rebuild(&k, &CornerRecord::Setback(record)).is_ok();
    let mut recharted = fill.clone();
    recharted.net = swap_and_reverse_v(&fill.net);
    let mut changed_net = fill.clone();
    let index = changed_net.net.points.len() / 2;
    let weight = changed_net.net.weights.as_ref().map_or(1., |w| w[index]);
    changed_net.net.points[index][0] += 0.25 * weight;
    let mut changed_station = fill.clone();
    let round = &mut changed_station.rounds[0];
    round.end += if round.corner_above { -0.25 } else { 0.25 };
    let mut changed_plane = fill.clone();
    let plane = &mut changed_plane.faces[0];
    for (point, normal) in plane.point.iter_mut().zip(plane.normal) {
        *point += 0.25 * normal;
    }
    let expected = [true, true, false, false, false, false, false, false, false];
    let records = [fill.clone(), recharted, changed_net, changed_station, changed_plane,
        SetbackCornerRecord { patch: 1, ..fill.clone() }, SetbackCornerRecord { patch: 6, ..fill.clone() },
        SetbackCornerRecord { order: 3, ..fill.clone() }, SetbackCornerRecord { tol: 0., ..fill }];
    print!("rebuild");
    for (record, expected) in records.into_iter().zip(expected) {
        let result = can_rebuild(record);
        if result != expected {
            return Err("the pinned setter returned an unexpected rebuild decision".into());
        }
        print!("\t{}", u8::from(result));
    }
    println!();
    containment_probe(&k)
}

fn emit_record_net(name: &str, form: &NurbsSurfaceRecord) {
    print!("{name}\t{}\t{}\t{}\t{}", form.u_degree, form.v_degree, form.u_count, form.v_count);
    for value in form.u_knots.iter().chain(&form.v_knots) {
        print!("\t{value:.17e}");
    }
    for (i, point) in form.points.iter().enumerate() {
        let w = form.weights.as_ref().map_or(1., |weights| weights[i]);
        for value in [point[0], point[1], point[2], w] {
            print!("\t{value:.17e}");
        }
    }
    println!();
}

fn swap_and_reverse_v(form: &NurbsSurfaceRecord) -> NurbsSurfaceRecord {
    let (u, v) = (form.u_count as usize, form.v_count as usize);
    let indices: Vec<_> = (0..v).flat_map(|i| (0..u).rev().map(move |j| j * v + i)).collect();
    let sum = form.u_knots[0] + form.u_knots.last().unwrap();
    NurbsSurfaceRecord {
        u_degree: form.v_degree, v_degree: form.u_degree, u_count: form.v_count, v_count: form.u_count,
        u_knots: form.v_knots.clone(), v_knots: form.u_knots.iter().rev().map(|k| sum - k).collect(),
        points: indices.iter().map(|&i| form.points[i]).collect(),
        weights: form.weights.as_ref().map(|weights| indices.iter().map(|&i| weights[i]).collect()),
    }
}

fn containment_probe(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let w = 0.5f64.sqrt();
    let points = [Point3::new(1., 0., 0.), Point3::new(1., 0., 1.), Point3::new(1., 1., 0.),
        Point3::new(1., 1., 1.), Point3::new(0., 1., 0.), Point3::new(0., 1., 1.)];
    let quarter = BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 2, v_degree: 1, control_points: &points, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[3, 3], v_multiplicities: &[2, 2], u_knots: &[0., 1.], v_knots: &[0., 1.],
        knot_type: KnotType::Unspecified, weights: Some(&[1., 1., w, w, 1., 1.]), uv_domain: None,
    })?;
    let fill = Fill { patches: vec![quarter], ..Fill::default() };
    let planes = [Face::plane(Point3::ZERO, Vec3::new(w, w, 0.))];
    print!("containment");
    for (tolerance, convex) in [(2., true), (1.001, true), (0.9, true), (1e-6, false)] {
        print!("\t{:.17e}", containment(k, &fill, &planes, convex, tolerance)?);
    }
    println!();
    Ok(())
}

fn observe_solids() -> Result<(), Box<dyn Error>> {
    for (name, radii) in [("box", [2.; 3]), ("unequal", [1.25, 2., 1.75])] {
        let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
        let mut body = executive_box(&mut k, radii, Some(6.), true)?;
        emit_solid(&k, &mut body, name, 1)?;
    }
    Ok(())
}

pub(super) fn g2_solid_fixture() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe_g2_solids().map_err(|err| err.to_string()))?
        .join().map_err(|_| "G2 setback solid probe panicked")??;
    Ok(())
}

fn observe_g2_solids() -> Result<(), Box<dyn Error>> {
    use solidcore_tess::{MeshTolerance, plan};
    for (name, radii, station, thumbweight) in [
        ("equal-area", [2.; 3], Some(6.), GN_THUMBWEIGHT_EQUAL_AREA),
        ("fixed-weight", [1.25, 2., 1.75], Some(6.), 0.),
        ("automatic", [1.25, 2., 1.75], None, GN_THUMBWEIGHT_EQUAL_AREA),
    ] {
        let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
        let mut body = executive_box_with_section(&mut k, radii, station, station.is_some(),
            FilletSurfaceGeneratorType::BlendCurve, 2, thumbweight, 0.).map_err(|err| format!("{name}: {err}"))?;
        emit_solid(&k, &mut body, name, 2)?;
        let (record, _) = super::to_record(&mut k, &mut body)?;
        let (planned, stats) = plan(&record, &MeshTolerance::chord(0.035), 16. * 3_f64.sqrt())?;
        let (mesh, refused) = planned.welded()?;
        if !stats.unmeshed.is_empty() || !refused.is_empty() {
            return Err(format!("{name}: unmeshed faces {:?}, {refused:?}", stats.unmeshed).into());
        }
        super::measure_mesh(&format!("{name}-mesh"), &mesh);
    }
    Ok(())
}

pub(super) fn eased_solid_fixture() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| {
            let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
            let mut body = executive_box_with_section(&mut k, [2.; 3], Some(6.), true,
                FilletSurfaceGeneratorType::Circular, 1, 1., 4.).map_err(|err| err.to_string())?;
            emit_eased_forms(&k, &body).map_err(|err| err.to_string())?;
            emit_solid(&k, &mut body, "eased", 2).map_err(|err| err.to_string())
        })?.join().map_err(|_| "eased setback solid probe panicked")??;
    Ok(())
}

fn emit_eased_forms(k: &Kernel, body: &solidcore::Brep) -> Result<(), Box<dyn Error>> {
    let mut found = false;
    for &id in body.face_list() {
        let Some(surface) = face::surface(body, id)? else { continue };
        if !matches!(surface.procedural_blend(), Some(BlendRef::Corner { .. })) {
            continue;
        }
        let CornerRecord::Setback(record) = corner_to_record(k, surface)? else { continue };
        emit_record_net(&format!("eased-fill-{}", record.patch), &record.net);
        if record.patch == 0 {
            found = true;
            for (i, round) in record.rounds.iter().enumerate() {
                let net = match &round.surface {
                    SupportRecord::Nurbs { form, .. } => form,
                    SupportRecord::Blend(blend) => &blend.net,
                };
                println!("eased-round-{i}-settings\t{}\t{:.17e}\t{}", u8::from(round.along_u), round.end,
                    u8::from(round.corner_above));
                emit_record_net(&format!("eased-round-{i}"), net);
            }
        }
    }
    if !found {
        return Err("missing eased setback definition".into());
    }
    Ok(())
}

fn emit_solid(k: &Kernel, body: &mut solidcore::Brep, name: &str, order: u32) -> Result<(), Box<dyn Error>> {
    let area = brep_area(k, body, 1e-9)?;
    let volume = brep_volume_default(k, body, 1e-9)?;
    println!("{name}-solid\t{}\t{}\t{}\t{area:.17e}\t{volume:.17e}",
        body.vertices().ids().count(), body.edge_list().len(), body.face_list().len());
    let mut trims = [0usize; 6];
    for &id in body.face_list() {
        let Some(surface) = face::surface(body, id)? else { continue };
        if !matches!(surface.procedural_blend(), Some(BlendRef::Corner { .. })) {
            continue;
        }
        let CornerRecord::Setback(record) = corner_to_record(k, surface)? else { continue };
        if record.order != order {
            return Err(format!("{name}: unexpected fill order {}", record.order).into());
        }
        let loops = face::loops(body, id, false, None)?;
        let [rim] = loops.as_slice() else { return Err("expected a single setback patch loop".into()) };
        trims[record.patch as usize] = loopuse::loop_edgeuses(body, *rim)?.len();
        if record.patch < 3 {
            print!("{name}-patch-{}-corners", record.patch);
            for uv in [Point2::new(0., 0.), Point2::new(0., 1.), Point2::new(1., 0.), Point2::new(1., 1.)] {
                let point = surface.evaluate_point(k, uv)?;
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
            }
            println!();
        }
    }
    if trims != [5, 5, 5, 4, 4, 4] {
        return Err(format!("invalid setback patch loops: {trims:?}").into());
    }
    print!("{name}-patch-loops");
    for count in trims {
        print!("\t{count}");
    }
    println!();
    Ok(())
}

fn observe_graph() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let planes = axes().map(|axis| Face::plane(Point3::ZERO, -axis));
    for (name, order, permuted) in [("box", [0, 1, 2], false), ("permuted", [2, 0, 1], true)] {
        let faces = order.map(|i| planes[i]);
        let surfaces = order.into_iter().enumerate()
            .map(|(i, axis)| box_round(axis, 1, permuted && i == 1, permuted).map(Surface::from))
            .collect::<Result<Vec<_>, _>>()?;
        let rounds: Vec<_> = surfaces.iter().enumerate().map(|(i, surface)| {
            let corner_above = permuted && i == 1;
            Round { surface, along: SurfParamType::U, end: if corner_above { 16. } else { 6. }, corner_above }
        }).collect();
        let fill = fill_hole(&kernel, &faces, &rounds, 1, 1e-9).map_err(|e| format!("{name} graph: {e:?}"))?;
        print!("{name}-graph\t{}", fill.degree);
        for ((round, face), reversed) in fill.round.iter().zip(&fill.face).zip(&fill.reversed) {
            print!("\t{round}\t{face}\t{}", u8::from(*reversed));
        }
        println!();
        for (i, patch) in fill.patches.into_iter().enumerate() {
            let surface = Surface::from(patch);
            print!("{name}-graph-{i}");
            for u in [0., 0.25, 0.6, 1.] {
                for v in [0., 0.25, 0.6, 1.] {
                    let jet = surface.evaluate_simple(&kernel, Point2::new(u, v), 1, 1, EvaluateFlags::default())?;
                    for value in [jet[0][0], jet[1][0], jet[0][1]] {
                        print!("\t{:.17e}\t{:.17e}\t{:.17e}", value.x, value.y, value.z);
                    }
                }
            }
            println!();
        }
    }
    Ok(())
}

fn axes() -> [Vec3; 3] {
    [Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.), Vec3::new(0., 0., 1.)]
}

fn observe() -> Result<(), Box<dyn Error>> {
    let ortho = axes();
    let planes = ortho.map(|axis| Face::plane(Point3::ZERO, -axis));
    let box_edges = std::array::from_fn::<_, 3, _>(|i| Edge {
        away: ortho[i], radius: 2., faces: [(i + 1) % 3, (i + 2) % 3],
    });
    emit_distances("box-distances", &planes, &box_edges)?;
    let skew = [ortho[0], Vec3::new(0.5, 0.75f64.sqrt(), 0.), Vec3::new(0., 0.6, 0.8)];
    let skew_faces: [Face; 3] = std::array::from_fn(|i| {
        let normal = skew[(i + 2) % 3].cross(skew[(i + 1) % 3]).unitize().unwrap();
        Face::plane(Point3::ZERO, normal)
    });
    let skew_edges: [Edge; 3] = std::array::from_fn(|i| Edge {
        away: skew[i], radius: [1.0, 2.0, 3.0][i], faces: box_edges[i].faces,
    });
    emit_distances("skew-distances", &skew_faces, &skew_edges)?;
    let four = [Vec3::new(1., 0., 1.), Vec3::new(0., 1., 1.), Vec3::new(-1., 0., 1.), Vec3::new(0., -1., 1.)]
        .map(|direction| direction.unitize().unwrap());
    let four_faces: [Face; 4] = std::array::from_fn(|i| {
        Face::plane(Point3::ZERO, four[(i + 1) % 4].cross(four[i]).unitize().unwrap())
    });
    let four_edges: [Edge; 4] = std::array::from_fn(|i| Edge {
        away: four[i], radius: [1.0, 1.5, 2.0, 1.25][i], faces: [(i + 3) % 4, i],
    });
    emit_distances("four-distances", &four_faces, &four_edges)?;
    for (key, edges, reason) in [
        ("zero-radius", vec![Edge { radius: 0., ..box_edges[0] }, box_edges[1], box_edges[2]], "positive radius"),
        ("missing-edge", box_edges[..2].to_vec(), "exactly two"),
        ("same-line", vec![Edge { away: -ortho[1], ..box_edges[0] }, box_edges[1], box_edges[2]], "one line"),
    ] {
        let err = distances(&planes, &edges).err().ok_or("expected distance refusal")?;
        emit_refusal(key, err.reason, reason)?;
    }

    let origin = Point3::new(1., -2., 3.);
    let base = Face { point: origin, normal: ortho[0], radius: 4., ..Face::default() };
    for (name, face) in [
        ("plane", base),
        ("cylinder", Face { kind: FaceKind::Cylinder, ..base }),
        ("cone", Face { kind: FaceKind::Cone, slope: 0.75, ..base }),
        ("sphere-outside", Face { kind: FaceKind::Sphere, side: -1., ..base }),
    ] {
        print!("{name}-height");
        for point in [origin, origin + Vec3::new(3., 4., 5.), origin + Vec3::new(2., 0., -1.)] {
            let (height, normal) = face.distance(point);
            for value in [height, normal.x, normal.y, normal.z] {
                print!("\t{value:.17e}");
            }
        }
        println!();
    }

    let k = Kernel::default();
    emit_fill(&k, "box", &planes, [0, 1, 2], 1, false)?;
    emit_fill(&k, "permuted", &[planes[2], planes[0], planes[1]], [2, 0, 1], 1, true)?;
    emit_fill(&k, "g2", &planes, [0, 1, 2], 2, false)?;
    let net = box_round(0, 1, false, false)?;
    let support = Surface::from(net);
    let regular = Round { surface: &support, along: SurfParamType::U, end: 6., corner_above: false };
    for (key, faces, rounds, reason) in [
        ("off-face", [planes[0], Face { point: Point3::new(0., -1., 0.), ..planes[1] }, planes[2]],
            [regular; 3], "none of the faces"),
        ("ambiguous-face", [planes[1], planes[1], planes[2]], [regular; 3], "two of the faces"),
        ("open-cycle", planes, [regular; 3], "more than two"),
        ("wrong-end", planes, [Round { corner_above: true, ..regular }, regular, regular], "outside its rails"),
    ] {
        let err = fill_hole(&k, &faces, &rounds, 1, 1e-9).err().ok_or("expected fill refusal")?;
        emit_refusal(key, err.reason, reason)?;
    }
    super::setback_springs::emit_fixture()?;
    super::setback_clearance::emit()?;
    super::setback_sections::emit()?;
    emit_executive()
}

// Replays the executive sequence in issue_2365_nxn_setback_corners::round_set_back.
fn emit_executive() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let body = executive_box(&mut k, [2.; 3], Some(6.), false)?;
    let mut sections = [[Point3::ZERO; 2]; 3];
    let mut known = [false; 3];
    let mut patches = 0;
    for &id in body.face_list() {
        let Some(surface) = face::surface(&body, id)? else { continue };
        if !matches!(surface.procedural_blend(), Some(BlendRef::Corner { .. })) {
            continue;
        }
        let CornerRecord::Setback(record) = corner_to_record(&k, surface)? else { continue };
        patches += 1;
        if record.patch >= 3 {
            continue;
        }
        let midpoint = surface.evaluate_point(&k, Point2::new(0., 0.5))?;
        let directions = [midpoint.x, midpoint.y, midpoint.z];
        let axis = directions.iter().position(|value| (*value - 6.).abs() <= record.tol)
            .ok_or("setback face has no round end at 6")?;
        if known[axis] {
            return Err("repeated setback end".into());
        }
        known[axis] = true;
        sections[axis] = [
            surface.evaluate_point(&k, Point2::new(0., 0.))?,
            surface.evaluate_point(&k, Point2::new(0., 1.))?,
        ];
        print!("executive-section-{axis}");
        for i in 0..=8 {
            let p = surface.evaluate_point(&k, Point2::new(0., f64::from(i) / 8.))?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
        }
        println!();
    }
    if patches != 6 || !known.into_iter().all(|seen| seen) {
        return Err(format!("incomplete setback solid: {patches} faces").into());
    }
    let directions = axes();
    for face in 0..3 {
        let p = (face + 1) % 3;
        let q = (face + 2) % 3;
        let in_plane = |pair: [Point3; 2]| pair.into_iter().find(|point| point.dot(directions[face]).abs() < 1e-9)
            .ok_or("missing rail end on a box face");
        let support = Face::plane(Point3::ZERO, -directions[face]);
        let spring = solidcore::blend::blend_setback::spring_curve(&support, in_plane(sections[p])?, -directions[p],
            in_plane(sections[q])?, directions[q]).map_err(|error| format!("executive spring: {error:?}"))?;
        super::setback_springs::emit_nets(&format!("executive-{face}"), &spring);
    }
    Ok(())
}

fn executive_box(k: &mut Kernel, radii: [f64; 3], setback: Option<f64>, explicit_fill: bool) -> Result<solidcore::Brep, Box<dyn Error>> {
    executive_box_with_section(k, radii, setback, explicit_fill, FilletSurfaceGeneratorType::Circular, 1, 1., 0.)
}

fn executive_box_with_section(k: &mut Kernel, radii: [f64; 3], setback: Option<f64>, explicit_fill: bool,
    generator: FilletSurfaceGeneratorType, order: u32, thumbweight: f64, ease: f64) -> Result<solidcore::Brep, Box<dyn Error>>
{
    let vertex = Point3::ZERO;
    let mut body = create_box(k, vertex, 16., 16., 16.)?;
    let [a, b, c] = axes().map(|axis| find_edge(&body, vertex, vertex + axis * 16.).map(|(edge, _)| edge));
    let corner_vertex = body.vertices().ids().find(|&v| body.vertex(v).is_ok_and(|data| data.point == vertex))
        .ok_or("missing box corner")?;
    {
        let mut session = FilletSession::new(k, &mut body)?;
        session.prepare_per_edge_constant_radius(k, &[a?, b?, c?], &radii, &[generator], order, thumbweight)?;
        if explicit_fill {
            session.set_set_back_fill(corner_vertex, setback.ok_or("missing explicit setback")?, ease, false);
        } else {
            session.add_set_back_vertex(corner_vertex);
        }
        session.create_corners(k, None)?;
        let corner = session.fillet_corners()?.into_iter().find(|&id| session.corner(id).is_ok_and(|c| c.vertex == Some(corner_vertex)))
            .ok_or("missing setback corner")?;
        if let Some(value) = setback.filter(|_| !explicit_fill) {
            session.set_corner_setback(corner, value)?;
        }
        session.do_filleting(k, None)?;
    }
    if !check_brep(k, &mut body, CheckLevel::Level2)?.lines().is_empty() {
        return Err("invalid setback solid".into());
    }
    Ok(body)
}

pub(super) fn emit_refusal(name: &str, actual: Option<&str>, expected: &str) -> Result<(), Box<dyn Error>> {
    if !actual.is_some_and(|reason| reason.contains(expected)) {
        return Err(format!("{name}: unexpected refusal {actual:?}").into());
    }
    println!("{name}\t0");
    Ok(())
}

fn emit_distances(name: &str, faces: &[Face], edges: &[Edge]) -> Result<(), Box<dyn Error>> {
    let result = distances(faces, edges).map_err(|error| format!("{error:?}"))?;
    print!("{name}");
    for (least, distance) in result.least.into_iter().zip(result.setbacks) {
        print!("\t{least:.17e}\t{distance:.17e}");
    }
    println!();
    Ok(())
}

pub(super) fn box_round(axis: usize, order: usize, reverse: bool, variable_speed: bool) -> Result<BSplineSurface, Box<dyn Error>> {
    let (f, g) = ((axis + 1) % 3, (axis + 2) % 3);
    let at = |t: f64, face: f64, other: f64| {
        let mut p = [0.; 3];
        p[axis] = t;
        p[f] = face;
        p[g] = other;
        Point3::new(p[0], p[1], p[2])
    };
    let mut stations = if variable_speed { vec![6., 8.5, 16.] } else { vec![6., 16.] };
    if reverse {
        stations.reverse();
    }
    let mut points = Vec::new();
    let mut weights = Vec::new();
    let across = if order == 1 { 3 } else { 6 };
    for station in &stations {
        let (a, edge, b) = if reverse {
            (at(*station, 2., 0.), at(*station, 0., 0.), at(*station, 0., 2.))
        } else {
            (at(*station, 0., 2.), at(*station, 0., 0.), at(*station, 2., 0.))
        };
        if order == 1 {
            let c = if variable_speed { 2.0 } else { 1.0 };
            points.extend([a, edge, b]);
            weights.extend([1., c * 0.5f64.sqrt(), c * c]);
        } else {
            points.extend([a, (a + edge) * 0.5, edge, edge, (edge + b) * 0.5, b]);
            weights.extend([1., 0.4, 0.1, 0.1, 0.4, 1.]);
        }
    }
    Ok(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: stations.len() - 1, v_degree: across - 1, control_points: &points,
        form: BSplineSurfaceForm::Unspecified, u_multiplicities: &[stations.len(); 2], v_multiplicities: &[across; 2],
        u_knots: &[6., 16.], v_knots: &[0., 1.], knot_type: KnotType::Unspecified,
        weights: Some(&weights), uv_domain: None,
    })?)
}

fn emit_fill(k: &Kernel, name: &str, faces: &[Face; 3], axes: [usize; 3], order: usize, permuted: bool)
    -> Result<(), Box<dyn Error>>
{
    let mut surfaces = Vec::new();
    for (i, axis) in axes.into_iter().enumerate() {
        let net = box_round(axis, order, permuted && i == 1, permuted)?;
        emit_net(&format!("{name}-input-{i}"), &net)?;
        surfaces.push(Surface::from(net));
    }
    let rounds: Vec<_> = surfaces.iter().enumerate().map(|(i, surface)| {
        let corner_above = permuted && i == 1;
        Round { surface, along: SurfParamType::U, end: if corner_above { 16. } else { 6. }, corner_above }
    }).collect();
    let fill = fill_hole(k, faces, &rounds, order, 1e-9).map_err(|error| format!("{name}: {error:?}"))?;
    print!("{name}-cycle");
    for ((r, f), rev) in fill.round.iter().zip(&fill.face).zip(&fill.reversed) {
        print!("\t{r}\t{f}\t{}", u8::from(*rev));
    }
    println!();
    for (i, patch) in fill.patches.iter().take(3).enumerate() {
        let surface = Surface::from(patch.clone());
        print!("{name}-boundary-{i}");
        for sample in 0..=8 {
            let v = f64::from(sample) / 8.;
            let jet = surface.evaluate_simple(k, Point2::new(0., v), 2, 1, EvaluateFlags::default())?;
            for vector in [jet[0][0], jet[1][0], jet[0][1], jet[2][0]] {
                for value in [vector.x, vector.y, vector.z] {
                    print!("\t{value:.17e}");
                }
            }
        }
        println!();
    }
    Ok(())
}

pub(super) fn emit_net(name: &str, net: &BSplineSurface) -> Result<(), Box<dyn Error>> {
    let c = net.canonical()?;
    let count_u = c.u_multiplicities.iter().sum::<usize>() - c.u_degree - 1;
    let count_v = c.v_multiplicities.iter().sum::<usize>() - c.v_degree - 1;
    print!("{name}\t{}\t{}\t{count_u}\t{count_v}", c.u_degree, c.v_degree);
    for (knots, mults) in [(&c.u_knots, &c.u_multiplicities), (&c.v_knots, &c.v_multiplicities)] {
        for (knot, &multiplicity) in knots.iter().zip(mults) {
            for _ in 0..multiplicity {
                print!("\t{knot:.17e}");
            }
        }
    }
    for (i, point) in c.control_points.iter().enumerate() {
        let weight = c.weights.get(i).copied().unwrap_or(1.);
        for value in [point.x * weight, point.y * weight, point.z * weight, weight] {
            print!("\t{value:.17e}");
        }
    }
    println!();
    Ok(())
}
