use solidcore::{
    Vec3,
    curve::plane_of::plane_of,
    math::Point3,
    query::{member_turn::measure_square_turn, vertex_meet::points_meet},
};
use solidcore_ops::{curve_knots, curve_plane, cylinder_wall, member_turn, vertex_meet};
use solidcore_record::brep::{Curve, Frame};
use std::f64::consts::FRAC_1_SQRT_2;

mod face_curve_queries;
mod curve_deviation_queries;
mod curve_measurements;
mod planar_spline_workflows;
mod bounded_curve_projections;
mod planar_fit_projections;
mod hatch_geometry;
mod affine_operations;
mod cell_grid_profiles;
mod cell_grid_field;
mod planar_profile_topology;
mod planar_sheet_readback;
mod planar_region_boolean;
mod prism_certificates;
mod profile_recognition;
mod planar_path_export;
mod planar_edge_fitting;
mod planar_mesh_fill;
mod quality_mesh;
mod mesh_placement;
mod nurbs_mesh_grids;
mod nurbs_trimmed_mesh;
mod indexed_planar_faces;
mod prism_cut_parts;
mod projected_outlines;
mod outline_stretches;
mod face_interior_silhouettes;
mod toroidal_silhouettes;
mod freeform_projected_silhouettes;
mod projected_track_cuts;
mod projected_visibility;
mod projected_scene;
mod projected_shadows;
mod projected_scene_budgets;
mod projected_scene_center;
mod projected_trim_sampling;
mod projected_workers;
mod projected_analytic_rays;
mod developed_panels;
mod sheet_layout;
mod sheet_hermite;
mod certified_projected_curve_pairs;
mod geodesic_offsets;
mod fit_edit_points;
mod rebuild_curves;
mod control_point_edits;
mod curvature_samples;
mod face_point_geometry;
mod seam_continuity;
mod seam_reports;
mod sheet_seams;
mod contact_regions;
mod proto_vertices;
mod proto_self_loops;
mod curve_lengths;
mod face_curve_classification;
mod loop_and_poly_properties;
mod face_surface_feet;
mod face_tool_sections;
mod polygon_brep_topology;
mod point_set_bounds;
mod point_sequence;
mod certified_arc;
mod sweep_record_curves;
mod sweep_path_queries;
mod sweep_profile_queries;
mod segmented_sweep_bodies;
mod placed_sweep;
mod sweep_surface_labels;
mod procedural_path_sweep;
mod screw_sweep_definition;
mod implicit_iso_curves;
mod spline_piece_bounds;
mod topology_clearance;
mod tolerance_gap_pass;
mod boolean_tolerances;
mod body_topology_predicates;
mod volume_enclosure;
mod body_validation;
mod shell_connectivity;
mod shell_containment;
mod face_loop_validation;
mod face_support_validation;
mod extrusion_point_queries;
mod extrusion_plane_sections;
mod extrusion_pairs;
mod extrusion_recognition;
mod untrim_faces;
mod mesh_simplification;
mod certified_curve_gaps;
mod face_pole_validation;
mod face_vertex_uses;
mod vertex_loop_validity;
mod face_vertex_sectors;
mod edge_geometry_validation;
mod spline_knot_validation;
mod surface_control_nets;
mod surface_control_seams;
mod face_control_planes;
mod surface_mirror_match;
mod surface_boundary_match;
mod spline_sheet_grid;
mod free_curve_sampling;
mod mesh_tolerances;
mod sheet_orientation;
mod boolean_operands;
mod boolean_body_sections;
mod boolean_face_selection;
mod boolean_composition;
mod body_splits;
mod brep_planar_sections;
mod boundary_intersections;
mod directed_projections;
mod face_trim_edits;
mod surface_seam_placement;
mod curve_tight_bounds;
mod mesh_topology;
mod spline_volume;
mod deforming_volumes;
mod volume_composition;
mod volume_image_bounds;
mod volume_exact_spline;
mod volume_analytic_images;
mod volume_queries;

fn main() {
    if std::env::args().nth(1).as_deref() == Some("dense-nurbs-mesh") {
        nurbs_trimmed_mesh::dense();
        return;
    }
    let o = [0.; 3];
    let z = [0., 0., 1.];
    let x = [1., 0., 0.];
    for (name, axis, normal, line) in [
        ("turn-parallel", z, x, [0., 1., 0.]),
        ("turn-diagonal", z, x, [1., 1., 0.]),
        ("turn-sloped", z, x, [1., 1., 5.]),
        ("turn-half", z, x, x),
        ("turn-flipped", z, x, [-1., -1., -5.]),
        ("turn-along", z, x, z),
        ("turn-side", z, z, z),
        ("turn-bad", z, x, [f64::NAN, 0., 0.]),
        ("turn-zero", z, x, o),
        ("turn-oblique", [1., 1., 1.], [2., -2., 0.], [1., 0., 3.]),
        ("turn-almost-axis", z, x, [5e-10, 0., 1.]),
    ] {
        let result = member_turn::parallel_turn(axis, normal, line);
        let success = match result {
            Ok(turn) => [0., turn],
            Err(member_turn::ParallelTurnError::NotASide) => [1., 0.],
            Err(member_turn::ParallelTurnError::NotALine) => [2., 0.],
            Err(member_turn::ParallelTurnError::AlongAxis) => [3., 0.],
        };
        let measure = measure_square_turn(Vec3::from(axis), Vec3::from(normal), Vec3::from(line))
            .map_or([0.; 4], |m| [1., m.turn, m.normal_along_axis, m.line_off_axis]);
        row(name, success.into_iter().chain(measure));
    }

    let b = [3., 4., 0.];
    for (name, a, ta, b, tb) in [
        ("meet-touch", o, 2., b, 3.),
        ("meet-contained", o, 6., b, 0.),
        ("meet-below", o, f64::from_bits(5.0_f64.to_bits() - 1), b, 0.),
        ("meet-equal", b, 1e-7, b, 2e-7),
        ("meet-near", o, 1e-7, [1.5e-7, 0., 0.], 1e-7),
        ("meet-apart", o, 1e-7, [2.1e-7, 0., 0.], 1e-7),
        ("meet-invalid", o, -1., b, 3.),
        ("meet-nan", [f64::NAN, 0., 0.], 3., b, 3.),
    ] {
        let a0 = points_meet(Point3::from_array(a), ta, Point3::from_array(b), tb);
        let b0 = vertex_meet::points_meet(a, ta, b, tb);
        assert_eq!(a0, b0);
        row(name, [if a0.is_some() { 1. } else { 0. }, a0.unwrap_or(0.)]);
    }

    let spline = |points: [[f64; 3]; 4]| Curve::Spline { knots: [vec![0.; 4], vec![1.; 4]].concat(), points: points.to_vec() };
    let line = |start, end| Curve::Line { start, end };
    let tilted = Frame { origin: [1., 2., 3.], x_axis: [FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.],
        y_axis: [-0.5, 0.5, FRAC_1_SQRT_2] };
    plane("plane-wave", &[
        spline([[0., 0., 5.], [10., 4., 5.], [20., -3., 5.], [30., 2., 5.]]),
        line([30., 2., 5.], [0., 0., 5.]),
    ], 1e-6);
    let twisted = |h| spline([o, [10., 0., 0.], [10., 10., 0.], [0., 10., h]]);
    plane("plane-twisted", &[twisted(1.)], 1e-6);
    plane("plane-loose", &[twisted(1.)], 2.);
    plane("plane-slight", &[twisted(1e-8)], 1e-6);
    plane("plane-collinear", &[line(o, [1.; 3]), Curve::Polyline { points: vec![[2.; 3], [5.; 3]] }], 1e-6);
    plane("plane-point", &[line([1., 2., 3.], [1., 2., 3.])], 1e-6);
    plane("plane-circle", &[Curve::Circle { frame: tilted.clone(), radius: 4. }], 1e-9);
    plane("plane-ellipse", &[Curve::Ellipse { frame: tilted, radii: [4., 2.] }], 1e-9);
    plane("plane-rational", &[Curve::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![[0., 0., 3., 1.], [5., 2., 6., 2.], [4., 0., 1.5, 0.5]],
    }], 1e-6);
    plane("plane-bad-weight", &[Curve::RationalSpline {
        knots: vec![0., 0., 1., 1.], homogeneous: vec![[0., 0., 0., 1.], [1., 0., 0., -1.]]
    }], 1e-6);
    plane("plane-overflow", &[Curve::Polyline { points: vec![o, [1e200, 0., 0.], [0., 1e200, 0.]] }], 1e-6);
    plane("plane-empty", &[], 1e-6);

    wall_frames();
    curve_joints();
    face_curve_queries::run();
    face_curve_classification::run();
    curve_deviation_queries::run();
    curve_measurements::run();
    planar_spline_workflows::run();
    bounded_curve_projections::run();
    planar_fit_projections::run();
    hatch_geometry::run();
    affine_operations::run();
    cell_grid_profiles::run();
    cell_grid_field::run();
    planar_profile_topology::run();
    planar_sheet_readback::run();
    fit_edit_points::run();
    rebuild_curves::run();
    control_point_edits::run();
    curvature_samples::run();
    face_point_geometry::run();
    seam_continuity::run();
    seam_reports::run();
    sheet_seams::run();
    contact_regions::run();
    proto_vertices::run();
    proto_self_loops::run();
    curve_lengths::run();
    loop_and_poly_properties::run();
    face_surface_feet::run();
    face_tool_sections::run();
    polygon_brep_topology::run();
    point_set_bounds::run();
    point_sequence::run();
    certified_arc::run();
    sweep_record_curves::run();
    sweep_path_queries::run();
    sweep_profile_queries::run();
    segmented_sweep_bodies::run();
    placed_sweep::run();
    sweep_surface_labels::run();
    procedural_path_sweep::run();
    screw_sweep_definition::run();
    implicit_iso_curves::run();
    spline_piece_bounds::run();
    topology_clearance::run();
    tolerance_gap_pass::run();
    boolean_tolerances::run();
    body_topology_predicates::run();
    volume_enclosure::run();
    body_validation::run();
    shell_connectivity::run();
    shell_containment::run();
    face_loop_validation::run();
    face_loop_validation::run_coincidence();
    face_support_validation::run();
    extrusion_point_queries::run();
    extrusion_plane_sections::run();
    extrusion_pairs::run();
    extrusion_recognition::run();
    face_pole_validation::run();
    face_vertex_uses::run();
    vertex_loop_validity::run();
    face_vertex_sectors::run();
    edge_geometry_validation::run();
    spline_knot_validation::run();
    mesh_simplification::run();
    certified_curve_gaps::run();
    let untrim_input = std::env::args_os().nth(2).expect("untrim input directory");
    surface_control_nets::run();
    surface_control_seams::run();
    face_control_planes::run();
    surface_mirror_match::run();
    surface_boundary_match::run();
    spline_sheet_grid::run();
    free_curve_sampling::run();
    mesh_tolerances::run();
    curve_tight_bounds::run();
    mesh_topology::run();
    spline_volume::run();
    deforming_volumes::run();
    volume_composition::run();
    volume_image_bounds::run();
    volume_exact_spline::run();
    volume_analytic_images::run();
    volume_queries::run();
    sheet_orientation::run();
    boolean_operands::run();
    boolean_body_sections::run();
    boolean_face_selection::run();
    boolean_composition::run();
    body_splits::run();
    brep_planar_sections::run();
    boundary_intersections::run();
    directed_projections::run();
    face_trim_edits::run();
    surface_seam_placement::run();
    untrim_faces::run(std::path::Path::new(&untrim_input));
    planar_region_boolean::run();
    prism_certificates::run();
    profile_recognition::run();
    planar_path_export::run();
    planar_edge_fitting::run();
    planar_mesh_fill::run();
    quality_mesh::run();
    mesh_placement::run();
    nurbs_mesh_grids::run();
    nurbs_trimmed_mesh::run();
    indexed_planar_faces::run();
    prism_cut_parts::run();
    projected_outlines::run();
    outline_stretches::run();
    face_interior_silhouettes::run();
    toroidal_silhouettes::run();
    freeform_projected_silhouettes::run();
    projected_track_cuts::run();
    projected_visibility::run();
    projected_scene::run();
    projected_shadows::run();
    projected_scene_budgets::run();
    projected_scene_center::run();
    projected_trim_sampling::run();
    projected_workers::run();
    projected_analytic_rays::run();
    developed_panels::run();
    sheet_layout::run();
    sheet_hermite::run();
    certified_projected_curve_pairs::run();
    geodesic_offsets::run();
}

fn wall_frames() {
    let z = [0., 0., 1.];
    let y = [0., 1., 0.];
    for (name, normal, offset, axis, radius, exterior, tolerance) in [
        ("wall-exterior", y, [0., 10., 0.], z, 10., true, 1e-8),
        ("wall-bore", y, [0., 8., 0.], z, 8., false, 1e-8),
        ("wall-bore-flipped", [0., -1., 0.], [0., 8., 0.], z, 8., false, 1e-8),
        ("wall-wrong-side", y, [0., -10., 0.], z, 10., true, 1e-8),
        ("wall-clear", y, [0., 9., 0.], z, 10., true, 1e-8),
        ("wall-across", z, [0., 0., 10.], z, 10., false, 1e-8),
        ("wall-limit", y, [0., 9.5, 2.], z, 10., true, 0.05),
        ("wall-past-limit", y, [0., 9.499, 2.], z, 10., true, 0.05),
        ("wall-oblique", [FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.], [3., 3., 7.], [0., 0., -1.],
            6. * FRAC_1_SQRT_2, true, 1e-8),
    ] {
        match cylinder_wall::wall_frame(normal, offset, axis, radius, exterior, tolerance) {
            Some(frame) => row(name, [1.].into_iter().chain(frame.radial).chain(frame.tangent)),
            None => row(name, [0.]),
        }
    }
}

fn curve_joints() {
    let knots = vec![0., 0., 0., 0.2, 0.4, 0.4, 0.8, 0.8, 0.8, 1., 1., 1.];
    let plain = Curve::Spline { knots: knots.clone(), points: vec![[0.; 3]; 9] };
    let rational = Curve::RationalSpline { knots, homogeneous: vec![[0., 0., 0., 0.5]; 9] };
    let periodic = Curve::Spline { knots: vec![-1., 0., 1., 2., 3., 4., 5.], points: vec![[0.; 3]; 5] };
    for (name, curve, interval) in [
        ("joints-plain", &plain, [0., 1.]),
        ("joints-open", &plain, [0.4, 0.8]),
        ("joints-subinterval", &plain, [0.4, 1.]),
        ("joints-rational", &rational, [0., 1.]),
        ("joints-periodic", &periodic, [0., 4.]),
        ("joints-expanded-interval", &periodic, [-2., 6.]),
    ] {
        let knots = curve_knots::joints(curve, interval).unwrap();
        row(name, [knots.len() as f64].into_iter().chain(knots));
    }
}

fn plane(name: &str, source: &[Curve], tolerance: f64) {
    let input: Vec<_> = source.iter().map(|curve| solidcore_convert::curve(curve).unwrap()).collect();
    let ops = match curve_plane::plane_of(source) { Ok(Some(_)) => 1., Ok(None) => 0., Err(_) => 2. };
    match plane_of(&input, tolerance) {
        Ok(Some(p)) => row(name, [1., ops, p.origin.x, p.origin.y, p.origin.z, p.normal.x, p.normal.y, p.normal.z, p.deviation]),
        Ok(None) => row(name, [0., ops]),
        Err(_) => row(name, [2., ops]),
    }
}

fn row(name: &str, values: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
