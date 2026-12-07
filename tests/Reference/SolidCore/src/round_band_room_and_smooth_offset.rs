// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the straight-edge band room regressions and selected offset surfaces.

use std::error::Error;
use solidcore::{Brep, Kernel, SolidError, Vec3,
    blend::{band_room::{BandRoom, EndRoom, band_room, law_fits_band}, fillet_executive::FilletLaw, round_room::RoundRefusal},
    boolean::api_brep::boolean_difference,
    curve::curve::Curve,
    kernel::UpstreamFixes,
    primitive::{api_curves::create_line_segment, api_primitives::{create_box, create_cylinder, create_sphere_no_pole}},
    query::api_queries::edge_closest_point,
    sweep::api_brep::create_taper_extrude,
    topology::{EdgeId, VertexId, edge::start_end_vertices, face::p1::swap_uv},
};
use solidcore_ops::{Body, offset_surface, session, stitch::{open_edges, sew}, sweep::{Curve as ProfileCurve, planar_faces}};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    let p = Vec3::new;
    let mut b = create_box(&mut k, Vec3::ZERO, 30., 20., 10.)?;
    capacity("box", &k, &mut b, p(15., 0., 10.), p(0., 0., 10.), &[0.1, 0.5, 0.9])?;
    let bite = create_box(&mut k, p(10., 5., 5.), 10., 20., 10.)?;
    let mut notched = boolean_difference(&mut k, b, bite)?;
    capacity("notch", &k, &mut notched, p(15., 0., 10.), p(0., 0., 10.), &[0.1, 0.5])?;

    let mut wedge = prism(&mut k, &[(0., 0.), (40., 0.), (0., 20.)])?;
    let stations = [0.125, 0.25, 0.5, 0.75, 0.875];
    let guide = p(20., 0., 15.);
    let start = p(0., 0., 15.);
    capacity("wedge-forward", &k, &mut wedge, guide, start, &stations)?;
    capacity("wedge-backward", &k, &mut wedge, guide, p(40., 0., 15.), &stations)?;
    let diagonal = find_edge(&k, &wedge, p(20., 10., 15.))?;
    emit("both-ends", [f64::from(matches!(band_room(&k, &mut wedge, diagonal, &[0.5]),
        Err(SolidError::RoundRefused { refusal: RoundRefusal::FacesCloseAtBothEnds { .. }, .. })))]);

    let oblique = sew(&[&sheet([[0., 0., 0.], [40., 0., 0.], [40., 0., 15.], [0., 0., 15.]], None)?,
        &sheet([[0., 0., 0.], [0., 0., 15.], [20., 20., 15.], [20., 20., 0.]], None)?], 1e-5)?.body;
    capacity("oblique", &k, &mut oblique.kernel(), p(0., 0., 7.5), Vec3::ZERO, &[0.2, 0.8])?;

    let hole = ProfileCurve::Arc { center: [15., 6., 10.], axis: [0., 0., -1.], reference: [1., 0., 0.], radius: 2.,
        start: 0., end: std::f64::consts::TAU };
    let holed = sew(&[&sheet([[0., 0., 10.], [30., 0., 10.], [30., 20., 10.], [0., 20., 10.]], Some(hole))?,
        &sheet([[0., 0., 0.], [30., 0., 0.], [30., 0., 10.], [0., 0., 10.]], None)?], 1e-5)?.body;
    capacity("curved-hole", &k, &mut holed.kernel(), p(15., 0., 10.), p(0., 0., 10.), &[0.1, 0.5])?;
    let mut trapezoid = prism(&mut k, &[(0., 0.), (40., 0.), (30., 20.), (0., 20.)])?;
    let leaning = find_edge(&k, &trapezoid, p(15., 20., 15.))?;
    let Err(SolidError::RoundRefused { refusal: RoundRefusal::TaperEndUnsupported { vertex, lean }, .. }) =
        band_room(&k, &mut trapezoid, leaning, &[0.5]) else { return Err("expected a leaning-end refusal".into()); };
    emit("lean", [trapezoid.vertex(vertex)?.point.x, lean.ok_or("missing measured lean")?]);

    let edge = find_edge(&k, &wedge, guide)?;
    let (first, _) = vertices(&wedge, edge)?;
    let reversed = (wedge.vertex(first)?.point - start).length() > 1e-8;
    let stations = if reversed { [1., 0.75, 0.5, 0.25, 0.] } else { [0., 0.25, 0.5, 0.75, 1.] };
    let constant = FilletLaw::of_radii(1, &[0., 0., 1., 1.], &[12., 12.], reversed)?;
    let Err(SolidError::RoundRefused { refusal: RoundRefusal::RoomRunsOut { at, largest, .. }, .. }) =
        law_fits_band(&k, &mut wedge, edge, &stations, &constant) else { return Err("expected a radius refusal".into()); };
    let fitted = FilletLaw::of_radii(1, &[0., 0., 1., 1.], &[15., 0.], reversed)?;
    emit("law", [if reversed { 1. - at } else { at }, largest,
        f64::from(law_fits_band(&k, &mut wedge, edge, &stations, &fitted).is_ok())]);

    let sphere = Body::from_kernel(create_sphere_no_pole(&mut k, Vec3::ZERO, 10.)?);
    let (_, order) = sphere.to_record()?;
    let ids: Vec<_> = (0..order.faces.len()).collect();
    offset_case("smooth-sphere", offset_surface(&sphere, &order, &ids, 2., 0.01)?)?;
    let outer = create_cylinder(&mut k, Vec3::ZERO, 10., 20.)?;
    let bore = create_cylinder(&mut k, p(0., 0., -1.), 5., 22.)?;
    let pipe = Body::from_kernel(boolean_difference(&mut k, outer, bore)?);
    let (_, order) = pipe.to_record()?;
    let q = 5. / 2f64.sqrt();
    let inner = pipe.face_at(&order, [q, q, 10.], 1e-6)?.ok_or("missing inner cylinder wall")?;
    offset_case("inner-cylinder", offset_surface(&pipe, &order, &[inner], 1., 0.01)?)?;
    swap_uv(&k, &mut pipe.kernel(), order.faces[inner])?;
    let (_, order) = pipe.to_record()?;
    let inner = pipe.face_at(&order, [q, q, 10.], 1e-6)?.ok_or("missing reversed inner cylinder wall")?;
    offset_case("inner-cylinder-reversed", offset_surface(&pipe, &order, &[inner], 1., 0.01)?)?;
    Ok(())
}

fn capacity(key: &str, k: &Kernel, b: &mut Brep, guide: Vec3, origin: Vec3, stations: &[f64]) -> Result<(), Box<dyn Error>> {
    let edge = find_edge(k, b, guide)?;
    let (first, _) = vertices(b, edge)?;
    let reverse = (b.vertex(first)?.point - origin).length() > 1e-8;
    let asked: Vec<_> = stations.iter().map(|&s| if reverse { 1. - s } else { s }).collect();
    let BandRoom { at_start, at_end, stations, .. } = band_room(k, b, edge, &asked)?;
    let (start, end) = if reverse { (at_end, at_start) } else { (at_start, at_end) };
    let end_values = |end| match end {
        EndRoom::Square(r) => [1., r.lower, r.upper],
        EndRoom::ClosesToPoint => [2., 0., 0.],
        EndRoom::Undecided => [0., 0., 0.],
    };
    emit(key, end_values(start).into_iter().chain(end_values(end))
        .chain(stations.iter().flat_map(|r| [r.lower, r.upper])));
    Ok(())
}

fn prism(k: &mut Kernel, points: &[(f64, f64)]) -> solidcore::Result<Brep> {
    let curves: Vec<Curve> = (0..points.len()).map(|i| {
        let ((x, y), (u, v)) = (points[i], points[(i + 1) % points.len()]);
        create_line_segment(Vec3::new(x, y, 0.), Vec3::new(u, v, 0.)).map(Curve::from)
    }).collect::<solidcore::Result<_>>()?;
    let refs: Vec<_> = curves.iter().map(Some).collect();
    create_taper_extrude(k, &refs, 15., 0., 3, false)
}

fn sheet(points: [[f64; 3]; 4], hole: Option<ProfileCurve>) -> solidcore_ops::Result<Body> {
    let curves: Vec<_> = (0..points.len()).map(|i| ProfileCurve::Line { start: points[i], end: points[(i + 1) % points.len()] })
        .chain(hole).collect();
    planar_faces(&curves)
}

fn find_edge(k: &Kernel, b: &Brep, p: Vec3) -> Result<EdgeId, Box<dyn Error>> {
    for &e in b.edge_list() {
        if edge_closest_point(k, b, e, p)?.closest.distance < 1e-8 { return Ok(e); }
    }
    Err("missing guiding edge".into())
}

fn vertices(b: &Brep, e: EdgeId) -> Result<(VertexId, VertexId), Box<dyn Error>> {
    let (Some(a), Some(b)) = start_end_vertices(b, e)? else { return Err("missing end vertex".into()); };
    Ok((a, b))
}

fn offset_case(key: &str, (body, closed): (Body, bool)) -> Result<(), Box<dyn Error>> {
    let (_, order) = body.to_record()?;
    emit(key, [order.faces.len() as f64, order.edges.len() as f64, open_edges(&body)?.len() as f64,
        f64::from(closed), body.area(1e-8)?, if closed { body.volume(1e-8)? } else { 0. }]);
    Ok(())
}

fn emit(key: &str, numbers: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for number in numbers { print!("\t{number:.17e}"); }
    println!();
}
