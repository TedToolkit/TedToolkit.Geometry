// Runs the original inputs and observation schemas against the current SolidCraft pin.
#![allow(dead_code)]

use std::{env, error::Error};

#[path = "../../SolidCore/src/analytic_curve_forms.rs"]
mod analytic_curve_forms;
#[path = "../../SolidCore/src/analytic_surface_forms.rs"]
mod analytic_surface_forms;
#[path = "../../SolidCore/src/angular_face_merge.rs"]
mod angular_face_merge;
#[path = "../../SolidCore/src/ball_corners.rs"]
mod ball_corners;
#[path = "../../SolidCore/src/body_contact.rs"]
mod body_contact;
#[path = "../../SolidCore/src/body_topology_order.rs"]
mod body_topology_order;
#[path = "../../SolidCore/src/boundary_blend_options.rs"]
mod boundary_blend_options;
#[path = "../../SolidCore/src/cash_karp_quadrature.rs"]
mod cash_karp_quadrature;
#[path = "../../SolidCore/src/circular_rounds.rs"]
mod circular_rounds;
#[path = "../../SolidCore/src/coarse_mesh.rs"]
mod coarse_mesh;
#[path = "../../SolidCore/src/composite_curve_operations.rs"]
mod composite_curve_operations;
#[path = "../../SolidCore/src/composite_trim_ranges.rs"]
mod composite_trim_ranges;
#[path = "../../SolidCore/src/conic_form.rs"]
mod conic_form;
#[path = "../../SolidCore/src/conical_apex_and_torus_offset.rs"]
mod conical_apex_and_torus_offset;
#[path = "../../SolidCore/src/coons_corner_refinement.rs"]
mod coons_corner_refinement;
#[path = "../../SolidCore/src/coons_face_twists.rs"]
mod coons_face_twists;
#[path = "../../SolidCore/src/curve_contact_proofs.rs"]
mod curve_contact_proofs;
#[path = "../../SolidCore/src/curve_path_proofs.rs"]
mod curve_path_proofs;
#[path = "../../SolidCore/src/curved_end_round.rs"]
mod curved_end_round;
#[path = "../../SolidCore/src/degenerate_span_repair.rs"]
mod degenerate_span_repair;
#[path = "../../SolidCore/src/eased_corner_fan.rs"]
mod eased_corner_fan;
#[path = "../../SolidCore/src/edge_sag_queries.rs"]
mod edge_sag_queries;
#[path = "../../SolidCore/src/endpoint_contacts.rs"]
mod endpoint_contacts;
#[path = "../../SolidCore/src/exact_round_and_face_offsets.rs"]
mod exact_round_and_face_offsets;
#[path = "../../SolidCore/src/extrusion_plane_slabs.rs"]
mod extrusion_plane_slabs;
#[path = "../../SolidCore/src/face_bounds_without_edges.rs"]
mod face_bounds_without_edges;
#[path = "../../SolidCore/src/face_continuation.rs"]
mod face_continuation;
#[path = "../../SolidCore/src/face_loop_containment.rs"]
mod face_loop_containment;
#[path = "../../SolidCore/src/face_merge.rs"]
mod face_merge;
#[path = "../../SolidCore/src/face_point_contacts.rs"]
mod face_point_contacts;
#[path = "../../SolidCore/src/face_squeeze.rs"]
mod face_squeeze;
#[path = "../../SolidCore/src/fillet_face_recognition.rs"]
mod fillet_face_recognition;
#[path = "../../SolidCore/src/folded_trims.rs"]
mod folded_trims;
#[path = "../../SolidCore/src/geometry_labels.rs"]
mod geometry_labels;
#[path = "../../SolidCore/src/high_order_rounds.rs"]
mod high_order_rounds;
#[path = "../../SolidCore/src/legacy_curve.rs"]
mod legacy_curve;
#[path = "../../SolidCore/src/line_queries.rs"]
mod line_queries;
#[path = "../../SolidCore/src/material_parts.rs"]
mod material_parts;
#[path = "../../SolidCore/src/mixed_corner_rail_crossings.rs"]
mod mixed_corner_rail_crossings;
#[path = "../../SolidCore/src/offset_curve_knots.rs"]
mod offset_curve_knots;
#[path = "../../SolidCore/src/offset_reach.rs"]
mod offset_reach;
#[path = "../../SolidCore/src/offset_ruled_and_blend_definitions.rs"]
mod offset_ruled_and_blend_definitions;
#[path = "../../SolidCore/src/open_edge_rounds.rs"]
mod open_edge_rounds;
#[path = "../../SolidCore/src/pcurve_loops.rs"]
mod pcurve_loops;
#[path = "../../SolidCore/src/pcurve_recovery.rs"]
mod pcurve_recovery;
#[path = "../../SolidCore/src/periodic_surfaces.rs"]
mod periodic_surfaces;
#[path = "../../SolidCore/src/placed_revolution_forms.rs"]
mod placed_revolution_forms;
#[path = "../../SolidCore/src/planar_trim_extension.rs"]
mod planar_trim_extension;
#[path = "../../SolidCore/src/point_picks.rs"]
mod point_picks;
#[path = "../../SolidCore/src/point_rounds.rs"]
mod point_rounds;
#[path = "../../SolidCore/src/polynomial_trim_bounds.rs"]
mod polynomial_trim_bounds;
#[path = "../../SolidCore/src/portable_blend_and_path.rs"]
mod portable_blend_and_path;
#[path = "../../SolidCore/src/portable_stitch.rs"]
mod portable_stitch;
#[path = "../../SolidCore/src/portable_validation.rs"]
mod portable_validation;
#[path = "../../SolidCore/src/prepared_corner_closure.rs"]
mod prepared_corner_closure;
#[path = "../../SolidCore/src/primitive_blend_and_swung.rs"]
mod primitive_blend_and_swung;
#[path = "../../SolidCore/src/primitive_boundary_cases.rs"]
mod primitive_boundary_cases;
#[path = "../../SolidCore/src/primitive_solids.rs"]
mod primitive_solids;
#[path = "../../SolidCore/src/projected_curve.rs"]
mod projected_curve;
#[path = "../../SolidCore/src/rational_conic.rs"]
mod rational_conic;
#[path = "../../SolidCore/src/rational_trim_bounds.rs"]
mod rational_trim_bounds;
#[path = "../../SolidCore/src/rebuilt_round_rails.rs"]
mod rebuilt_round_rails;
#[path = "../../SolidCore/src/rebuilt_round_sheets.rs"]
mod rebuilt_round_sheets;
#[path = "../../SolidCore/src/record_queries.rs"]
mod record_queries;
#[path = "../../SolidCore/src/restarted_splines.rs"]
mod restarted_splines;
#[path = "../../SolidCore/src/revolved_edge_and_vertex.rs"]
mod revolved_edge_and_vertex;
#[path = "../../SolidCore/src/ring_insertion.rs"]
mod ring_insertion;
#[path = "../../SolidCore/src/round_band_room_and_smooth_offset.rs"]
mod round_band_room_and_smooth_offset;
#[path = "../../SolidCore/src/round_rail_stations.rs"]
mod round_rail_stations;
#[path = "../../SolidCore/src/seam_angle_enclosure.rs"]
mod seam_angle_enclosure;
#[path = "../../SolidCore/src/sector_solids.rs"]
mod sector_solids;
#[path = "../../SolidCore/src/seeded_plane_section.rs"]
mod seeded_plane_section;
#[path = "../../SolidCore/src/selected_surface_sections.rs"]
mod selected_surface_sections;
#[path = "../../SolidCore/src/sheet_extension.rs"]
mod sheet_extension;
#[path = "../../SolidCore/src/short_edge_contraction.rs"]
mod short_edge_contraction;
#[path = "../../SolidCore/src/span_speed.rs"]
mod span_speed;
#[path = "../../SolidCore/src/step_analytic_faces.rs"]
mod step_analytic_faces;
#[path = "../../SolidCore/src/step_edge_parameters.rs"]
mod step_edge_parameters;
#[path = "../../SolidCore/src/step_protocol.rs"]
mod step_protocol;
#[path = "../../SolidCore/src/step_singular_faces.rs"]
mod step_singular_faces;
#[path = "../../SolidCore/src/straight_rounds.rs"]
mod straight_rounds;
#[path = "../../SolidCore/src/supported_corner_fan.rs"]
mod supported_corner_fan;
#[path = "../../SolidCore/src/surface_chart_alignment.rs"]
mod surface_chart_alignment;
#[path = "../../SolidCore/src/surface_distance_bounds.rs"]
mod surface_distance_bounds;
#[path = "../../SolidCore/src/surface_tangent_field.rs"]
mod surface_tangent_field;
#[path = "../../SolidCore/src/sweep_cleanup.rs"]
mod sweep_cleanup;
#[path = "../../SolidCore/src/sweep_end_geometry.rs"]
mod sweep_end_geometry;
#[path = "../../SolidCore/src/sweep_end_topology.rs"]
mod sweep_end_topology;
#[path = "../../SolidCore/src/sweep_motion.rs"]
mod sweep_motion;
#[path = "../../SolidCore/src/swung_and_offset_profiles.rs"]
mod swung_and_offset_profiles;
#[path = "../../SolidCore/src/tangent_chains.rs"]
mod tangent_chains;
#[path = "../../SolidCore/src/tangent_end_round.rs"]
mod tangent_end_round;
#[path = "../../SolidCore/src/translated_edge_sheet.rs"]
mod translated_edge_sheet;
#[path = "../../SolidCore/src/trim_flux.rs"]
mod trim_flux;
#[path = "../../SolidCore/src/wound_face_point_contacts.rs"]
mod wound_face_point_contacts;
#[path = "../../SolidCore/src/wound_trims.rs"]
mod wound_trims;

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = env::args().skip(1);
    let case = args.next().ok_or("usage: shared-fixtures CASE")?;
    if args.next().is_some() {
        return Err("usage: shared-fixtures CASE".into());
    }
    match case.as_str() {
        "analytic-curve-forms" => analytic_curve_forms::run()?,
        "analytic-surface-forms" => analytic_surface_forms::run()?,
        "angular-face-merge" => angular_face_merge::run()?,
        "ball-corners" => ball_corners::run()?,
        "body-contact" => body_contact::run()?,
        "body-topology-order" => body_topology_order::run()?,
        "boundary-blend-options" => boundary_blend_options::run()?,
        "cash-karp-quadrature" => cash_karp_quadrature::run()?,
        "circular-rounds" => circular_rounds::run()?,
        "coarse-mesh" => coarse_mesh::run()?,
        "composite-curve-operations" => composite_curve_operations::run()?,
        "composite-trim-ranges" => composite_trim_ranges::run()?,
        "conic-form" => conic_form::run()?,
        "conical-apex-and-torus-offset" => conical_apex_and_torus_offset::run()?,
        "coons-corner-refinement" => coons_corner_refinement::run()?,
        "coons-face-twists" => coons_face_twists::run()?,
        "curve-contact-proofs" => curve_contact_proofs::run()?,
        "curve-path-proofs" => curve_path_proofs::run()?,
        "curved-end-round" => curved_end_round::run()?,
        "degenerate-span-repair" => degenerate_span_repair::run()?,
        "eased-corner-fan" => eased_corner_fan::run()?,
        "edge-sag-queries" => edge_sag_queries::run()?,
        "endpoint-contacts" => endpoint_contacts::run()?,
        "equal-area-spline-rounds" => high_order_rounds::run_equal_area_spline_rounds()?,
        "exact-round-and-face-offsets" => exact_round_and_face_offsets::run()?,
        "extrusion-plane-monotone" => extrusion_plane_slabs::run_monotone(),
        "extrusion-plane-slabs" => extrusion_plane_slabs::run(),
        "face-bounds-without-edges" => face_bounds_without_edges::run()?,
        "face-continuation" => face_continuation::main(),
        "face-loop-bands" => face_loop_containment::run(Some(case.as_str()))?,
        "face-loop-torus" => face_loop_containment::run(Some(case.as_str()))?,
        "face-merge" => face_merge::run()?,
        "face-point-contacts" => face_point_contacts::run()?,
        "face-squeeze" => face_squeeze::run()?,
        "fillet-face-recognition" => fillet_face_recognition::main()?,
        "folded-trims" => folded_trims::run()?,
        "geometry-labels" => geometry_labels::run()?,
        "high-order-rounds" => high_order_rounds::run()?,
        "legacy-brep-file" => face_loop_containment::run(Some(case.as_str()))?,
        "legacy-curve" => legacy_curve::run()?,
        "line-queries" => line_queries::run()?,
        "material-parts" => material_parts::run()?,
        "mixed-corner-rail-crossings" => mixed_corner_rail_crossings::run()?,
        "offset-curve-knots" => offset_curve_knots::run()?,
        "offset-reach" => offset_reach::main()?,
        "offset-ruled-and-blend-definitions" => offset_ruled_and_blend_definitions::run()?,
        "open-edge-rounds" => open_edge_rounds::run()?,
        "pcurve-loops" => pcurve_loops::run()?,
        "pcurve-recovery" => pcurve_recovery::run()?,
        "periodic-surfaces" => periodic_surfaces::run()?,
        "placed-revolution-forms" => placed_revolution_forms::run()?,
        "planar-trim-extension" => planar_trim_extension::run()?,
        "point-picks" => point_picks::main(),
        "point-rounds" => point_rounds::run()?,
        "polynomial-trim-bounds" => polynomial_trim_bounds::run()?,
        "portable-blend-and-path" => portable_blend_and_path::run()?,
        "portable-stitch" => portable_stitch::run()?,
        "portable-validation" => portable_validation::run()?,
        "prepared-corner-closure" => prepared_corner_closure::run()?,
        "primitive-blend-and-swung" => primitive_blend_and_swung::run()?,
        "primitive-boundary-cases" => primitive_boundary_cases::run()?,
        "primitive-solids" => primitive_solids::run()?,
        "projected-curve" => projected_curve::run()?,
        "rational-conic" => rational_conic::run()?,
        "rational-trim-bounds" => rational_trim_bounds::run()?,
        "rebuilt-round-rails" => rebuilt_round_rails::run()?,
        "rebuilt-round-sheets" => rebuilt_round_sheets::run()?,
        "record-queries" => record_queries::run()?,
        "restarted-splines" => restarted_splines::run()?,
        "revolved-edge-and-vertex" => revolved_edge_and_vertex::run()?,
        "ring-insertion" => ring_insertion::run()?,
        "round-band-room-and-smooth-offset" => round_band_room_and_smooth_offset::run()?,
        "round-rail-stations" => round_rail_stations::run()?,
        "seam-angle-enclosure" => seam_angle_enclosure::run()?,
        "sector-solids" => sector_solids::run()?,
        "seeded-plane-section" => seeded_plane_section::run()?,
        "selected-surface-sections" => selected_surface_sections::run()?,
        "sheet-extension" => sheet_extension::run()?,
        "short-edge-contraction" => short_edge_contraction::run()?,
        "span-speed" => span_speed::run()?,
        "spline-round-knot-crossing" => high_order_rounds::run_spline_round_knot_crossing()?,
        "step-analytic-faces" => step_analytic_faces::run()?,
        "step-edge-parameters" => step_edge_parameters::run()?,
        "step-protocol" => step_protocol::run()?,
        "step-singular-faces" => step_singular_faces::run()?,
        "straight-rounds" => straight_rounds::run()?,
        "supported-corner-fan" => supported_corner_fan::run()?,
        "surface-chart-alignment" => surface_chart_alignment::run()?,
        "surface-distance-bounds" => surface_distance_bounds::run()?,
        "surface-tangent-field" => surface_tangent_field::run()?,
        "sweep-cleanup" => sweep_cleanup::run()?,
        "sweep-end-geometry" => sweep_end_geometry::run()?,
        "sweep-end-topology" => sweep_end_topology::run()?,
        "sweep-motion" => sweep_motion::run()?,
        "swung-and-offset-profiles" => swung_and_offset_profiles::run()?,
        "tangent-chains" => tangent_chains::main(),
        "tangent-end-chamfer" => tangent_end_round::run_chamfers()?,
        "tangent-end-round" => tangent_end_round::run()?,
        "translated-edge-sheet" => translated_edge_sheet::run()?,
        "trim-flux" => trim_flux::run()?,
        "vertex-fans" => face_loop_containment::run(Some(case.as_str()))?,
        "wound-face-point-contacts" => wound_face_point_contacts::run()?,
        "wound-trims" => wound_trims::run()?,
        _ => return Err(format!("unknown shared fixture {case}").into()),
    }
    Ok(())
}
