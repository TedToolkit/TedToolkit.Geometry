use solidcore::{Kernel, Vec3};
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::math::Point2;
use solidcore::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use solidcore::surface::procedural_blend::convert::{section_blend_rebuild, section_blend_to_record};
use solidcore::surface::surface::Surface;
use solidcore::nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic};
use solidcore::primitive::api_primitives::{create_box, create_plane};
use solidcore::sweep::section_blend::{EndOrder, FrameOptions, SectionFrame, section_blend, section_blend_surface,
    section_frames, section_frames_outward};
use solidcore::topology::brep::sheet::sheet_on;
use solidcore::topology::{Brep, EdgeId};
use solidcore_ops::Body;
use solidcore_ops::sweep::railed::{BlendFrame, Continuity, loft_blend, open_section_turns, point_frames};
use std::error::Error;

#[path = "rail_skin.rs"]
mod rail_skin;
#[path = "controlled_sweep.rs"]
mod controlled_sweep;
#[path = "skin_ends.rs"]
mod skin_ends;
#[path = "flat_skin_walls.rs"]
mod flat_skin_walls;
#[path = "directional_extrusion.rs"]
mod directional_extrusion;
#[path = "loft_circles.rs"]
mod loft_circles;
#[path = "portable_sweep_faces.rs"]
mod portable_sweep_faces;
#[path = "portable_profile_lofts.rs"]
mod portable_profile_lofts;
#[path = "natural_surface_faces.rs"]
mod natural_surface_faces;
#[path = "standalone_spline_construction.rs"]
mod standalone_spline_construction;
#[path = "curve_blend_and_departures.rs"]
mod curve_blend_and_departures;
#[path = "conic_and_spiral.rs"]
mod conic_and_spiral;
#[path = "boundary_sheets.rs"]
mod boundary_sheets;
#[path = "gordon_network.rs"]
mod gordon_network;
#[path = "spline_foundations.rs"]
mod spline_foundations;
#[path = "advanced_spline_basis.rs"]
mod advanced_spline_basis;
#[path = "scalar_splines_and_end_fits.rs"]
mod scalar_splines_and_end_fits;
#[path = "scalar_spline_editing.rs"]
mod scalar_spline_editing;
#[path = "bezier_geometry.rs"]
mod bezier_geometry;
#[path = "spline_surface_editing.rs"]
mod spline_surface_editing;
#[path = "homogeneous_surface_editing.rs"]
mod homogeneous_surface_editing;
#[path = "projective_curve_editing.rs"]
mod projective_curve_editing;
#[path = "spline_geometry_queries.rs"]
mod spline_geometry_queries;
#[path = "proportion_and_normal_jets.rs"]
mod proportion_and_normal_jets;
#[path = "advanced_geometry_queries.rs"]
mod advanced_geometry_queries;
#[path = "closed_and_extended_surfaces.rs"]
mod closed_and_extended_surfaces;
#[path = "spline_offsets.rs"]
mod spline_offsets;
#[path = "conditioned_surface_offsets.rs"]
mod conditioned_surface_offsets;
#[path = "surface_grid_fits.rs"]
mod surface_grid_fits;
#[path = "curve_polynomial_fits.rs"]
mod curve_polynomial_fits;
#[path = "nurbs_segment_distances.rs"]
mod nurbs_segment_distances;
#[path = "nurbs_line_plane_queries.rs"]
mod nurbs_line_plane_queries;
#[path = "ruling_queries.rs"]
mod ruling_queries;
#[path = "plan_basis_and_partials.rs"]
mod plan_basis_and_partials;
#[path = "iges_splines.rs"]
mod iges_splines;
#[path = "canonical_and_portable_splines.rs"]
mod canonical_and_portable_splines;
#[path = "portable_curve_offsets_and_loops.rs"]
mod portable_curve_offsets_and_loops;

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let mut linear = sections(2, 2);
    linear[0][0].p = Vec3::new(0., 0., 0.);
    linear[0][1].p = Vec3::new(4., 0., 1.);
    linear[1][0].p = Vec3::new(0., 3., 2.);
    linear[1][1].p = Vec3::new(4., 5., 0.);
    samples(&k, "linear", &Surface::from(section_blend(&linear, [EndOrder::G0; 2], [0.; 2])?))?;
    for (key, count, orders) in [("g1", 2, [EndOrder::G1; 2]), ("g2", 3, [EndOrder::G2, EndOrder::G0]),
        ("g3", 2, [EndOrder::G3; 2]), ("four", 4, [EndOrder::G2, EndOrder::G3]), ("five", 5, [EndOrder::G0, EndOrder::G1])] {
        let input = sections(count, 5);
        samples(&k, key, &Surface::from(section_blend(&input, orders, [0.2, -0.1])?))?;
    }

    let authored = sections(2, 4);
    let values: Vec<Vec<BlendFrame>> = authored.iter().map(|row| row.iter().map(|f| BlendFrame {
        p: arr(f.p), leave: arr(f.leave), bend: arr(f.bend), bend_change: arr(f.bend_change),
    }).collect()).collect();
    let body = loft_blend(&values, [Continuity::G1; 2], [0.2, -0.1])?;
    let (record, _) = body.to_record()?;
    println!("body\t{}\t{}\t{}\t{:.17e}", record.faces.len(), record.edges.len(), record.vertices.len(), body.area(1e-7)?);

    let mut moved = section_blend_surface(sections(4, 5), [EndOrder::G2, EndOrder::G3], [0.2, -0.1])?;
    let mut placement = Axis2Placement::IDENTITY;
    placement.translate(Vec3::new(4., -3., 1.));
    moved.transform(&k, &placement, Some(Vec3::new(2., 0.5, 1.5)))?;
    let mut shift = Axis2Placement::IDENTITY;
    shift.translate(Vec3::new(-1., 2., 3.));
    moved.transform(&k, &shift, None)?;
    let packed = section_blend_to_record(&moved)?;
    let rebuilt = section_blend_rebuild(&packed)?;
    samples(&k, "moved", &rebuilt)?;

    let points = point_frames(&[[0., 0., 0.], [3., 0., 0.], [3., 0., 0.], [3., 4., 0.]], [0., 0., 2.], 8)?;
    print!("points");
    for f in points { emit(f.p); emit(f.leave); emit(f.bend); emit(f.bend_change); }
    println!();
    let ends = [[[0., 0., 0.], [4., 0., 0.]], [[4., 3., 0.], [0., 3., 0.]], [[0., 5., 0.], [4., 5., 0.]],
        [[2., 4., 0.], [2., 6., 0.]]];
    print!("turns");
    for turn in open_section_turns(&ends)? { print!("\t{}", u8::from(turn)); }
    println!();
    println!("closed\t{}", u8::from(open_section_turns(&[[[0.;3], [0.;3]]]).is_err()));
    println!("invalid-crown\t{}", u8::from(section_blend(&authored, [EndOrder::G1;2], [3.1, 0.]).is_err()));
    let mut coincident = authored.clone();
    coincident[1][1].p = coincident[0][1].p;
    println!("coincident\t{}", u8::from(section_blend(&coincident, [EndOrder::G0;2], [0.;2]).is_err()));
    let mut missing = authored;
    missing[0][1].leave = Vec3::ZERO;
    println!("zero-leave\t{}", u8::from(section_blend(&missing, [EndOrder::G1;2], [0.;2]).is_err()));
    support_cases()?;
    rail_skin::run()?;
    controlled_sweep::run()?;
    skin_ends::run()?;
    flat_skin_walls::run()?;
    directional_extrusion::run()?;
    loft_circles::run()?;
    portable_sweep_faces::run()?;
    portable_profile_lofts::run()?;
    natural_surface_faces::run()?;
    standalone_spline_construction::run()?;
    curve_blend_and_departures::run()?;
    conic_and_spiral::run()?;
    boundary_sheets::run()?;
    gordon_network::run()?;
    spline_foundations::run()?;
    advanced_spline_basis::run()?;
    scalar_splines_and_end_fits::run()?;
    scalar_spline_editing::run()?;
    bezier_geometry::run()?;
    spline_surface_editing::run()?;
    homogeneous_surface_editing::run()?;
    projective_curve_editing::run()?;
    spline_geometry_queries::run()?;
    proportion_and_normal_jets::run()?;
    advanced_geometry_queries::run()?;
    closed_and_extended_surfaces::run()?;
    spline_offsets::run()?;
    conditioned_surface_offsets::run()?;
    surface_grid_fits::run()?;
    curve_polynomial_fits::run()?;
    nurbs_segment_distances::run()?;
    nurbs_line_plane_queries::run()?;
    ruling_queries::run()?;
    plan_basis_and_partials::run()?;
    iges_splines::run()?;
    canonical_and_portable_splines::run()?;
    portable_curve_offsets_and_loops::run()?;
    Ok(())
}

fn support_cases() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let plane = create_plane(&mut k, Vec3::ZERO, 6., 4.)?;
    let (plane, edges) = selected_edges(plane, &[[3., 0., 0.], [6., 2., 0.], [3., 4., 0.]])?;
    let mut plane = plane.kernel();
    let opts = FrameOptions { stations: 6, min_in_plane: 0.2 };
    let leave = Vec3::new(1., 2., 1.);
    print_frames("plane-chain", section_frames(&k, &plane, &edges[..2], leave, &opts)?);
    print_frames("plane-reversed-chain", section_frames(&k, &plane, &[edges[1], edges[0]], leave, &opts)?);
    print_frames("plane-outward", section_frames_outward(&k, &mut plane, &edges[..2], Vec3::X, 6)?);
    println!("normal-leave\t{}", u8::from(section_frames(&k, &plane, &edges[..2], Vec3::Z, &opts).is_err()));
    let any_share = FrameOptions { stations: 6, min_in_plane: 0. };
    println!("near-normal-leave\t{}", u8::from(section_frames(&k, &plane, &edges[..2], Vec3::new(1e-14, 0., 1.), &any_share).is_err()));
    println!("disjoint-chain\t{}", u8::from(section_frames(&k, &plane, &[edges[0], edges[2]], leave, &opts).is_err()));

    let controls = [(0., 0.), (1., 0.), (2., 1.)].into_iter().map(|(x, z)|
        vec![CPoint::new(x, 0., z, NOW), CPoint::new(x, 3., z, NOW)]).collect();
    let s = srf_basic::Surface::new(controls, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?;
    let spline = sheet_on(&mut k, Surface::from(BSplineSurface::from_nurb(s, false)), 1e-6)?.0;
    let (spline, edges) = selected_edges(spline, &[[1., 0., 0.25], [2., 1.5, 1.]])?;
    let mut spline = spline.kernel();
    print_frames("spline-chain", section_frames(&k, &spline, &edges, Vec3::new(1., 0.4, 0.3), &opts)?);
    print_frames("spline-outward", section_frames_outward(&k, &mut spline, &edges, Vec3::X, 6)?);

    let box_body = create_box(&mut k, Vec3::ZERO, 6., 4., 5.)?;
    let (box_body, edges) = selected_edges(box_body, &[[3., 0., 0.], [6., 0., 2.5], [6., 2., 5.]])?;
    let mut box_body = box_body.kernel();
    let mut projected = section_frames(&k, &box_body, &edges[..1], Vec3::new(1., 1., 0.1), &opts)?;
    let mut outward = section_frames_outward(&k, &mut box_body, &edges[..1], Vec3::new(0., -0.2, -1.), 6)?;
    projected.sort_by(|a, b| a.p.x.total_cmp(&b.p.x));
    outward.sort_by(|a, b| a.p.x.total_cmp(&b.p.x));
    print_frames("box-projected", projected);
    print_frames("box-outward", outward);
    println!("no-common-face\t{}", u8::from(section_frames(&k, &box_body, &edges, Vec3::X, &opts).is_err()));
    Ok(())
}

fn selected_edges(source: Brep, points: &[[f64; 3]]) -> Result<(Body, Vec<EdgeId>), Box<dyn Error>> {
    let body = Body::from_kernel(source);
    let (_, order) = body.to_record()?;
    let mut ids = Vec::new();
    for &point in points {
        let index = (0..order.edges.len())
            .filter_map(|i| body.edge_closest_point(&order, i, point).ok().flatten().map(|p| (i, p.distance)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .filter(|(_, distance)| *distance < 1e-6)
            .map(|(i, _)| i)
            .ok_or("Missing section edge")?;
        ids.push(order.edges[index]);
    }
    Ok((body, ids))
}

fn print_frames(key: &str, frames: Vec<SectionFrame>) {
    print!("{key}");
    for f in frames { emit(arr(f.p)); emit(arr(f.leave)); emit(arr(f.bend)); emit(arr(f.bend_change)); }
    println!();
}

fn sections(count: u32, stations: u32) -> Vec<Vec<SectionFrame>> {
    (0..count).map(|i| {
        let x = f64::from(i);
        (0..stations).map(|j| {
            let y = f64::from(j);
            let sign = if i + 1 == count { -1. } else { 1. };
            SectionFrame { p: Vec3::new(x + 0.1 * y * y, y, 0.01 * x * x * x + 0.3 * x * x - 0.2 * y),
                leave: Vec3::new(sign, 0., sign * 0.2), bend: Vec3::new(0., 0., 0.1), bend_change: Vec3::new(0., 0.05, 0.) }
        }).collect()
    }).collect()
}

fn samples(k: &Kernel, key: &str, surface: &Surface) -> Result<(), Box<dyn Error>> {
    print!("{key}");
    let flags = EvaluateFlags { non_zero_tangents: false, ..Default::default() };
    for (u, v) in [(0., 0.), (0., 0.5), (0.23, 0.37), (0.5, 0.8), (0.77, 0.19), (1., 0.25), (1., 1.)] {
        let d = surface.evaluate(k, Point2::new(u, v), 3, 1, flags)?;
        for p in [d[0][0], d[1][0], d[2][0], d[3][0], d[0][1]] { emit(arr(p)); }
    }
    println!();
    Ok(())
}

fn arr(p: Vec3) -> [f64; 3] { [p.x, p.y, p.z] }
fn emit([x,y,z]: [f64;3]) { print!("\t{x:.17e}\t{y:.17e}\t{z:.17e}"); }
