use solidcore::{error, geom, math, nurbs};
use solidcore::mass::integrator::properties::{brep_area, brep_volume_default};
use solidcore::eval::Frame;
use solidcore::math::{Point2, Point3};
use solidcore::primitive::api_primitives::create_cylindrical_box;
use solidcore::prism::extrude::extrude_region;
use solidcore::prism::profile::{Loop2, Region2, Seg2};
use solidcore::Kernel;
use solidcore_convert::brep::to_record;
use solidcore_tess::{MeshTolerance, WeldedMesh, plan};
use std::collections::BTreeMap;
use std::error::Error;

mod analytic_curve_forms;
mod coarse_mesh;
mod spline_trace_fit;
mod analytic_surface_forms;
mod conic_form;
mod edge_labels;
mod lower_topology;
mod offset_lifts;
mod rolling_ball_spines;
mod radial_topology;
mod shell_topology;
mod periodic_edges;
mod periodic_surfaces;
mod polynomial_trim_bounds;
mod rational_trim_bounds;
mod placed_revolution_forms;
mod surface_chart_alignment;
mod surface_boundary_extent;
mod pcurve_recovery;
mod pcurve_loops;
mod wound_trims;
mod fitted_trims;
mod folded_trims;
mod restarted_splines;
mod trim_flux;
mod step_exchange;
mod step_reference_validation;
mod step_mapped_topology;
mod translated_edge_sheet;
mod revolved_edge_and_vertex;
mod sweep_end_geometry;
mod cornered_sweep;
mod sweep_motion;
mod sweep_end_topology;
mod sweep_cleanup;
mod face_squeeze;
mod whole_body_sweep;
mod piecewise_merge;
mod step_splines;
mod step_pcurves;
mod step_sweeps;
mod step_instances;
mod step_spline_shell;
mod step_spline_seam;
mod step_solid;
mod step_voids;
mod step_assembly;
mod step_analytic_faces;
mod step_singular_faces;
mod step_exact_round;
mod straight_rounds;
mod high_order_rounds;
mod circular_rounds;
mod point_rounds;
mod ball_corners;
mod rounded_boxes;
mod selected_box_rounds;
mod mixed_box_rounds;
mod per_edge_box_rounds;
mod linear_radius_rounds;
mod cubic_radius_rounds;
mod radius_law_corners;
mod variable_edge_junctions;
mod spline_taper;
mod fillet_removal;
mod ring_removal;
mod open_edge_rounds;
mod face_bounds_without_edges;
mod edge_sag_queries;
mod face_point_contacts;
mod wound_face_point_contacts;
mod curved_end_round;
mod tangent_end_round;
mod drafted_tangent_round;
mod mixed_corner;
mod setback_corner;
mod setback_curvature;
mod setback_curved_boundary;
mod setback_hahn;
mod setback_ease;
mod setback_kept_faces;
mod setback_springs;
mod setback_clearance;
mod setback_sections;
mod setback_reference;
mod ring_insertion;
mod surface_sections;
mod seeded_plane_section;
mod selected_surface_sections;
mod round_rail_stations;
mod section_preparation;
mod trace_chart_preparation;
mod rebuilt_round_rails;
mod rebuilt_round_sheets;
mod transverse_cone_round_end;
mod variable_round_side_curve;
mod surface_distance_bounds;
mod body_contact;
mod portable_stitch;
mod face_merge;
mod angular_face_merge;
mod thread_root_merge;
mod portable_validation;
mod record_agreement;
mod degenerate_span_repair;
mod short_edge_contraction;
mod two_edge_sliver;
mod tolerance_defect_repair;
mod curved_measure_closure;
mod wire_edge_contraction;
mod cash_karp_quadrature;
mod span_speed;
mod line_queries;
mod curve_path_proofs;
mod endpoint_contacts;
mod offset_curve_knots;
mod curve_contact_proofs;
mod projected_curve;
mod spline_trim;
mod legacy_curve;
mod legacy_surface;
mod geometry_labels;
mod surface_grid_subdivision;
mod structured_face_grid;
mod coons_face_grid;
mod coons_face_twists;
mod coons_corner_refinement;
mod supported_corner_fan;
mod eased_corner_fan;
mod prepared_corner_closure;
mod prepared_triangle_corner;
mod mixed_corner_side_roles;
mod mixed_corner_rail_intersection;
mod mixed_corner_rail_crossings;
mod mixed_corner_tangent_side;
mod mixed_corner_rail_predictor;
mod trimmed_face_grid;
mod structured_mesh_sag;
mod nurbs_mesh_refusals;
mod record_queries;
mod material_parts;
mod body_topology_order;
mod native_binary_brep;
mod native_geometry_import;
mod native_exact_analytic;
mod native_exact_canal;
mod native_circular_chamfer;
mod knife_chamfer;
mod project_and_trim;
mod extrusion_plane_slabs;
mod step_protocol;
mod seam_angle_enclosure;
mod rational_round_sections;
mod tessellation_surface_chart;
mod tessellation_diagnostics;
mod partial_tessellation;
mod outline_contact;
mod planar_trim_extension;
mod sheet_extension;
mod section_blend;
mod step_edge_parameters;
mod rational_conic;
mod surface_tangent_field;
mod composite_curve_operations;
mod primitive_solids;
mod swung_and_offset_profiles;
mod sector_solids;
mod primitive_blend_and_swung;
mod boundary_blend_options;
mod primitive_boundary_cases;
mod portable_blend_and_path;
mod offset_ruled_and_blend_definitions;
mod exact_round_and_face_offsets;
mod round_band_room_and_smooth_offset;
mod variable_round_and_cone_offset;
mod conical_apex_and_torus_offset;
mod existing_apex_and_ball_offset;
mod toroidal_offset_limits;
mod trimmed_analytic_offsets;
mod conical_apex_trim;
mod opening_trimmed_cones;
mod curve_on_supports;
mod bernstein_surface;
mod offset_singularity;
mod offset_regularity;
mod certified_offset_fit;
mod freeform_face_offsets;
mod sheet_thicken;
mod wall_room;
mod planar_solid_shell;
mod round_solid_shell;
mod capped_analytic_shell;
mod selected_face_offsets;
mod followed_face_rounds;
mod coplanar_face_steps;
mod thin_feature_shells;
mod curved_branch_shells;
mod numeric_solvers;
mod multivariate_and_solutions;
mod spatial_search;
mod surface_normal_crossings;
use solidcore_tess::TessError;
type Result<T, E = TessError> = std::result::Result<T, E>;
use structured_mesh_sag::eval_message;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/hash.rs"]
mod hash;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/ring.rs"]
#[allow(dead_code)]
mod ring;
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/vec.rs"]
mod vec;
mod legacy_conic;
mod composite_trim_ranges;
mod step_faceted;
mod step_poles;
mod step_bands;
mod mesh_sizing;
mod mesh_refinement;
mod pole_reach;
mod rivet_sheet;
mod corner_normals;

// The pinned sector tests use the original parent type paths.
#[cfg(test)]
mod blend {
    pub(crate) mod blend_setback {
        pub(crate) use crate::setback_reference::{Net, Tensor};
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    match std::env::args().nth(1).as_deref() {
        Some("setback-graph") => return setback_corner::graph_fixture(),
        Some("setback-solid") => return setback_corner::solid_fixture(),
        Some("setback-g2-solid") => return setback_corner::g2_solid_fixture(),
        Some("setback-ease") => return setback_ease::run(),
        Some("setback-eased-solid") => return setback_corner::eased_solid_fixture(),
        Some("setback-curvature") => return setback_curvature::run(),
        Some("setback-curved-boundary") => return setback_curved_boundary::run(),
        Some("setback-rail-limits") => return setback_curved_boundary::run_rail_limits(),
        Some("setback-face-limits") => return setback_curved_boundary::run_face_limits(),
        Some("setback-short-limits") => return setback_curved_boundary::run_short_limits(),
        Some("setback-conical-preparation") => return setback_curved_boundary::run_conical(false),
        Some("setback-conical-insertion") => return setback_curved_boundary::run_conical(true),
        Some("setback-spherical") => return setback_curved_boundary::run_spherical(),
        Some("setback-definition") => return setback_corner::definition_fixture(),
        Some("setback-scale") => return setback_corner::scale_fixture(),
        Some("setback-hahn") => return setback_hahn::run(),
        Some("setback-kept-faces") => return setback_kept_faces::run(),
        Some("setback-qp") => return setback_reference::quadratic_program(),
        Some("setback-certificate") => return setback_reference::certificate(),
        Some("setback-sectors") => return setback_reference::sectors(),
        Some("curve-record") => return curve_record(),
        Some("surface-record") => return surface_record(),
        Some("surface-projection") => return surface_projection(),
        Some("curve-geometry") => return curve_geometry(),
        Some("uv-record") => return uv_record(),
        Some("face-labels") => return face_labels(),
        Some("planar-face") => return planar_face(),
        Some("edge-labels") => return edge_labels::run(),
        Some("lower-topology") => return lower_topology::run(),
        Some("radial-topology") => return radial_topology::run(),
        Some("shell-topology") => return shell_topology::run(),
        Some("periodic-edges") => return periodic_edges::run(),
        Some("periodic-surfaces") => return periodic_surfaces::run(),
        Some("polynomial-trim-bounds") => return polynomial_trim_bounds::run(),
        Some("rational-trim-bounds") => return rational_trim_bounds::run(),
        Some("conic-form") => return conic_form::run(),
        Some("analytic-curve-forms") => return analytic_curve_forms::run(),
        Some("analytic-surface-forms") => return analytic_surface_forms::run(),
        Some("placed-revolution-forms") => return placed_revolution_forms::run(),
        Some("surface-chart-alignment") => return surface_chart_alignment::run(),
        Some("surface-boundary-extent") => return surface_boundary_extent::run(),
        Some("pcurve-recovery") => return pcurve_recovery::run(),
        Some("pcurve-loops") => return pcurve_loops::run(),
        Some("wound-trims") => return wound_trims::run(),
        Some("fitted-trims") => return fitted_trims::run(),
        Some("folded-trims") => return folded_trims::run(),
        Some("restarted-splines") => return restarted_splines::run(),
        Some("trim-flux") => return trim_flux::run(),
        Some("step-exchange") => return step_exchange::run(),
        Some("step-splines") => return step_splines::run(),
        Some("step-pcurves") => return step_pcurves::run(),
        Some("step-sweeps") => return step_sweeps::run(),
        Some("step-instances") => return step_instances::run(),
        Some("step-spline-shell") => return step_spline_shell::run(),
        Some("step-spline-seam") => return step_spline_seam::run(),
        Some("step-solid") => return step_solid::run(),
        Some("step-voids") => return step_voids::run(),
        Some("step-assembly") => return step_assembly::run(),
        Some("step-analytic-faces") => return step_analytic_faces::run(),
        Some("step-singular-faces") => return step_singular_faces::run(),
        Some("step-exact-round") => return step_exact_round::run(),
        Some("straight-rounds") => return straight_rounds::run(),
        Some("high-order-rounds") => return high_order_rounds::run(),
        Some("equal-area-spline-rounds") => return high_order_rounds::run_equal_area_spline_rounds(),
        Some("spline-round-knot-crossing") => return high_order_rounds::run_spline_round_knot_crossing(),
        Some("offset-lifts") => return offset_lifts::run(),
        Some("analytic-offset-lifts") => return offset_lifts::run_analytic(),
        Some("swept-offset-lifts") => return offset_lifts::run_swept(),
        Some("nested-offset-lifts") => return offset_lifts::run_nested(),
        Some("extended-offset-lifts") => return offset_lifts::run_extended(),
        Some("analytic-offset-extension") => return offset_lifts::run_analytic_extension(),
        Some("analytic-round-stations") => return offset_lifts::run_analytic_round_stations(),
        Some("rolling-ball-spines") => return rolling_ball_spines::run(),
        Some("bounded-round-spines") => return rolling_ball_spines::run_bounded(),
        Some("circular-rounds") => return circular_rounds::run(),
        Some("point-rounds") => return point_rounds::run(),
        Some("ball-corners") => return ball_corners::run(),
        Some("rounded-boxes") => return rounded_boxes::run(),
        Some("selected-box-rounds") => return selected_box_rounds::run(),
        Some("mixed-box-rounds") => return mixed_box_rounds::run(),
        Some("per-edge-box-rounds") => return per_edge_box_rounds::run(),
        Some("linear-radius-rounds") => return linear_radius_rounds::run(),
        Some("cubic-radius-rounds") => return cubic_radius_rounds::run(),
        Some("radius-law-corners") => return radius_law_corners::run(),
        Some("variable-edge-junctions") => return variable_edge_junctions::run(),
        Some("spline-taper") => return spline_taper::run(),
        Some("fillet-removal") => return fillet_removal::run(),
        Some("ring-removal") => return ring_removal::run(),
        Some("open-edge-rounds") => return open_edge_rounds::run(),
        Some("face-bounds-without-edges") => return face_bounds_without_edges::run(),
        Some("edge-sag-queries") => return edge_sag_queries::run(),
        Some("face-point-contacts") => return face_point_contacts::run(),
        Some("wound-face-point-contacts") => return wound_face_point_contacts::run(),
        Some("step-reference-validation") => return step_reference_validation::run(),
        Some("step-mapped-topology") => return step_mapped_topology::run(),
        Some("translated-edge-sheet") => return translated_edge_sheet::run(),
        Some("revolved-edge-and-vertex") => return revolved_edge_and_vertex::run(),
        Some("sweep-end-geometry") => return sweep_end_geometry::run(),
        Some("cornered-sweep") => return cornered_sweep::run(),
        Some("sweep-motion") => return sweep_motion::run(),
        Some("sweep-end-topology") => return sweep_end_topology::run(),
        Some("sweep-cleanup") => return sweep_cleanup::run(),
        Some("face-squeeze") => return face_squeeze::run(),
        Some("whole-body-sweep") => return whole_body_sweep::run(),
        Some("piecewise-merge") => return piecewise_merge::run(),
        Some("coarse-mesh") => return coarse_mesh::run(),
        Some("spline-trace-fit") => return spline_trace_fit::run(),
        Some("curved-end-round") => return curved_end_round::run(),
        Some("tangent-end-round") => return tangent_end_round::run(),
        Some("tangent-end-chamfer") => return tangent_end_round::run_chamfers(),
        Some("drafted-tangent-round") => return drafted_tangent_round::run(),
        Some("mixed-corner") => return mixed_corner::run(),
        Some("setback-corner") => return setback_corner::run(),
        Some("ring-insertion") => return ring_insertion::run(),
        Some("surface-sections") => return surface_sections::run(),
        Some("seeded-plane-section") => return seeded_plane_section::run(),
        Some("selected-surface-sections") => return selected_surface_sections::run(),
        Some("round-rail-stations") => return round_rail_stations::run(),
        Some("section-preparation") => return section_preparation::run(),
        Some("trace-chart-preparation") => return trace_chart_preparation::run(),
        Some("rebuilt-round-rails") => return rebuilt_round_rails::run(),
        Some("rebuilt-round-sheets") => return rebuilt_round_sheets::run(),
        Some("transverse-cone-round-end") => return transverse_cone_round_end::run(),
        Some("variable-round-side-curve") => return variable_round_side_curve::run(),
        Some("surface-distance-bounds") => return surface_distance_bounds::run(),
        Some("body-contact") => return body_contact::run(),
        Some("portable-stitch") => return portable_stitch::run(),
        Some("face-merge") => return face_merge::run(),
        Some("angular-face-merge") => return angular_face_merge::run(),
        Some("thread-root-merge") => return thread_root_merge::run(),
        Some("portable-validation") => return portable_validation::run(),
        Some("record-agreement") => return record_agreement::run(),
        Some("degenerate-span-repair") => return degenerate_span_repair::run(),
        Some("short-edge-contraction") => return short_edge_contraction::run(),
        Some("two-edge-sliver") => return two_edge_sliver::run(),
        Some("tolerance-defect-repair") => return tolerance_defect_repair::run(),
        Some("curved-measure-closure") => return curved_measure_closure::run(),
        Some("wire-edge-contraction") => return wire_edge_contraction::run(),
        Some("cash-karp-quadrature") => return cash_karp_quadrature::run(),
        Some("span-speed") => return span_speed::run(),
        Some("line-queries") => return line_queries::run(),
        Some("curve-path-proofs") => return curve_path_proofs::run(),
        Some("endpoint-contacts") => return endpoint_contacts::run(),
        Some("offset-curve-knots") => return offset_curve_knots::run(),
        Some("curve-contact-proofs") => return curve_contact_proofs::run(),
        Some("projected-curve") => return projected_curve::run(),
        Some("spline-trim") => return spline_trim::run(),
        Some("legacy-curve") => return legacy_curve::run(),
        Some("legacy-curve-probe") => return legacy_curve::probe(),
        Some("legacy-surface") => return legacy_surface::run(),
        Some("geometry-labels") => return geometry_labels::run(),
        Some("surface-grid-subdivision") => return surface_grid_subdivision::run(),
        Some("structured-face-grid") => return structured_face_grid::run(),
        Some("coons-face-grid") => return coons_face_grid::run(),
        Some("coons-face-twists") => return coons_face_twists::run(),
        Some("coons-corner-refinement") => return coons_corner_refinement::run(),
        Some("supported-corner-fan") => return supported_corner_fan::run(),
        Some("eased-corner-fan") => return eased_corner_fan::run(),
        Some("prepared-corner-closure") => return prepared_corner_closure::run(),
        Some("prepared-triangle-corner") => return prepared_triangle_corner::run(),
        Some("prepared-mixed-corner") => return prepared_triangle_corner::run_mixed(),
        Some("mixed-corner-side-roles") => return mixed_corner_side_roles::run(),
        Some("mixed-corner-support-extension") => return mixed_corner_side_roles::run_extension(),
        Some("mixed-corner-rail-intersection") => return mixed_corner_side_roles::run_intersection(),
        Some("mixed-corner-rail-crossings") => return mixed_corner_rail_crossings::run(),
        Some("mixed-corner-rim-topology") => return mixed_corner_rail_crossings::run_rim(),
        Some("mixed-corner-unequal-radii") => return mixed_corner_rail_crossings::run_unequal(),
        Some("mixed-corner-curved-cap") => return mixed_corner_rail_crossings::run_curved_cap(),
        Some("mixed-corner-tangent-side") => return mixed_corner_tangent_side::run(),
        Some("mixed-corner-rail-predictor") => return mixed_corner_rail_predictor::run(),
        Some("mixed-corner-executive-roles") => return mixed_corner_side_roles::run_executive(),
        Some("trimmed-face-grid") => return trimmed_face_grid::run(),
        Some("trimmed-face-traces") => return trimmed_face_grid::run_traces(),
        Some("trimmed-face-pieces") => return trimmed_face_grid::run_pieces(),
        Some("structured-mesh-sag") => return structured_mesh_sag::run(),
        Some("face-refinement-reports") => return structured_mesh_sag::run_refinement_reports(),
        Some("nurbs-mesh-refusals") => return nurbs_mesh_refusals::run(),
        Some("record-queries") => return record_queries::run(),
        Some("material-parts") => return material_parts::run(),
        Some("body-topology-order") => return body_topology_order::run(),
        Some("native-binary-brep") => return native_binary_brep::run(),
        Some("native-geometry-import") => return native_geometry_import::run(),
        Some("native-exact-analytic") => return native_exact_analytic::run(),
        Some("native-exact-canal") => return native_exact_canal::run(),
        Some("native-rational-chamfer") => return native_exact_canal::run_chamfer(),
        Some("native-sized-chamfer") => return native_exact_canal::run_sized_chamfer(),
        Some("native-circular-chamfer") => return native_circular_chamfer::run(),
        Some("knife-chamfer") => return knife_chamfer::run(),
        Some("knife-chamfer-dimple") => return knife_chamfer::run_dimple(),
        Some("project-and-trim") => return project_and_trim::run(),
        Some("projected-slits") => return project_and_trim::run_slits(),
        Some("model-space-surface-trims") => return project_and_trim::run_surface_trims(),
        Some("creased-surface-trims") => return project_and_trim::run_creased_surface_trims(),
        Some("periodic-surface-trims") => return project_and_trim::run_periodic_surface_trims(),
        Some("extrusion-plane-slabs") => { extrusion_plane_slabs::run(); return Ok(()); },
        Some("extrusion-plane-monotone") => { extrusion_plane_slabs::run_monotone(); return Ok(()); },
        Some("step-protocol") => return step_protocol::run(),
        Some("seam-angle-enclosure") => return seam_angle_enclosure::run(),
        Some("projected-surface") => return project_and_trim::run_projected_surface(),
        Some("rational-round-sections") => return rational_round_sections::run(),
        Some("tessellation-pole-ranges") => return structured_mesh_sag::run_pole_ranges(),
        Some("boundary-chord-events") => return structured_mesh_sag::run_boundary_events(),
        Some("periodic-seam-sampling") => return structured_mesh_sag::run_periodic_seams(),
        Some("tessellation-surface-chart") => return tessellation_surface_chart::run(),
        Some("tessellation-diagnostics") => return tessellation_diagnostics::run(),
        Some("partial-tessellation") => return partial_tessellation::run(),
        Some("outline-contact") => return outline_contact::run(),
        Some("planar-trim-extension") => return planar_trim_extension::run(),
        Some("sheet-extension") => return sheet_extension::run(),
        Some("section-blend") => return section_blend::run(),
        Some("step-edge-parameters") => return step_edge_parameters::run(),
        Some("rational-conic") => return rational_conic::run(),
        Some("surface-tangent-field") => return surface_tangent_field::run(),
        Some("composite-curve-operations") => return composite_curve_operations::run(),
        Some("primitive-solids") => return primitive_solids::run(),
        Some("swung-and-offset-profiles") => return swung_and_offset_profiles::run(),
        Some("sector-solids") => return sector_solids::run(),
        Some("primitive-blend-and-swung") => return primitive_blend_and_swung::run(),
        Some("boundary-blend-options") => return boundary_blend_options::run(),
        Some("primitive-boundary-cases") => return primitive_boundary_cases::run(),
        Some("portable-blend-and-path") => return portable_blend_and_path::run(),
        Some("offset-ruled-and-blend-definitions") => return offset_ruled_and_blend_definitions::run(),
        Some("exact-round-and-face-offsets") => return exact_round_and_face_offsets::run(),
        Some("round-band-room-and-smooth-offset") => return round_band_room_and_smooth_offset::run(),
        Some("variable-round-and-cone-offset") => return variable_round_and_cone_offset::run(),
        Some("conical-apex-and-torus-offset") => return conical_apex_and_torus_offset::run(),
        Some("existing-apex-and-ball-offset") => return existing_apex_and_ball_offset::run(),
        Some("toroidal-offset-limits") => return toroidal_offset_limits::run(),
        Some("trimmed-analytic-offsets") => return trimmed_analytic_offsets::run(),
        Some("conical-apex-trim") => return conical_apex_trim::run(),
        Some("opening-trimmed-cones") => return opening_trimmed_cones::run(),
        Some("curve-on-supports") => return curve_on_supports::run(),
        Some("bernstein-surface") => return bernstein_surface::run(),
        Some("offset-singularity") => return offset_singularity::run(),
        Some("offset-regularity") => return offset_regularity::run(),
        Some("certified-offset-fit") => return certified_offset_fit::run(),
        Some("freeform-face-offsets") => return freeform_face_offsets::run(),
        Some("sheet-thicken") => return sheet_thicken::run(),
        Some("wall-room") => return wall_room::run(),
        Some("planar-solid-shell") => return planar_solid_shell::run(),
        Some("round-solid-shell") => return round_solid_shell::run(),
        Some("capped-analytic-shell") => return capped_analytic_shell::run(),
        Some("selected-face-offsets") => return selected_face_offsets::run(),
        Some("followed-face-rounds") => return followed_face_rounds::run(),
        Some("coplanar-face-steps") => return coplanar_face_steps::run(),
        Some("circular-face-steps") => return coplanar_face_steps::run_circular(),
        Some("curved-profile-face-steps") => return coplanar_face_steps::run_curved_profiles(),
        Some("nested-profile-face-steps") => return coplanar_face_steps::run_nested_profiles(),
        Some("thin-feature-shells") => return thin_feature_shells::run(),
        Some("curved-branch-shells") => return curved_branch_shells::run(),
        Some("pinched-curved-shells") => return curved_branch_shells::run_pinched(),
        Some("numeric-solvers") => return numeric_solvers::run(),
        Some("multivariate-and-solutions") => return multivariate_and_solutions::run(),
        Some("spatial-search") => return spatial_search::run(),
        Some("surface-normal-crossings") => return surface_normal_crossings::run(),
        Some("legacy-surface-probe") => return legacy_surface::probe(false),
        Some("legacy-surface-charts-probe") => return legacy_surface::probe(true),
        Some("legacy-conic") => return legacy_conic::run(),
        Some("legacy-conic-probe") => return legacy_conic::probe(),
        Some("composite-trim-ranges") => return composite_trim_ranges::run(),
        Some("step-faceted") => return step_faceted::run(),
        Some("step-poles") => return step_poles::run(),
        Some("step-bands") => return step_bands::run(),
        Some("mesh-sizing") => return mesh_sizing::run(),
        Some("mesh-refinement") => return mesh_refinement::run(),
        Some("corner-normals") => return corner_normals::run(),
        Some("pole-reach") => {
            let path = std::env::args_os().nth(2).ok_or("The pinned sliver fixture path is required")?;
            return pole_reach::run(std::path::Path::new(&path));
        }
        Some("rivet-sheet") => {
            let path = std::env::args_os().nth(2).ok_or("The pinned rivet sheet fixture path is required")?;
            return rivet_sheet::run(std::path::Path::new(&path));
        }
        _ => {}
    }
    let mut kernel = Kernel::default();
    let direct = create_cylindrical_box(&mut kernel, Point3::new(0.0, 0.0, 0.0), 4.0, 1.5, 3.5, 0.0, 360.0);
    println!("primitive\t{}", u8::from(direct.is_ok()));
    let mut body = match direct {
        Ok(body) => body,
        Err(error) => {
            eprintln!("SolidCore cylindrical box: {error}");
            kernel = Kernel::default();
            let frame = Frame { origin: [0.0, 0.0, 0.0], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] };
            let circle = |radius, sweep| Loop2 { segs: vec![Seg2::Arc {
                center: Point2::new(0.0, 0.0), radius, start: 0.0, sweep,
            }] };
            let annulus = Region2 {
                outer: circle(3.5, std::f64::consts::TAU),
                holes: vec![circle(1.5, -std::f64::consts::TAU)],
            };
            extrude_region(&mut kernel, &frame, &annulus, 0.0, 4.0)
                .map_err(|error| format!("annulus extrusion: {error:?}"))?
        }
    };
    let area = brep_area(&kernel, &mut body, 1e-6).map_err(|error| format!("area: {error:?}"))?;
    let volume = brep_volume_default(&kernel, &mut body, 1e-6).map_err(|error| format!("volume: {error:?}"))?;
    let (record, _) = to_record(&mut kernel, &mut body).map_err(|error| format!("record: {error:?}"))?;
    println!("body\t{}\t{}\t{}\t{}\t{area:.17}\t{volume:.17}",
        record.vertices.len(), record.edges.len(), record.faces.len(), record.regions.len());
    let (planned, stats) = plan(&record, &MeshTolerance::chord(0.005), 114.0_f64.sqrt())?;
    if !stats.unmeshed.is_empty() {
        return Err(format!("Unmeshed faces: {:?}", stats.unmeshed).into());
    }
    let (mesh, refused) = planned.welded()?;
    if !refused.is_empty() {
        return Err(format!("Refused faces: {refused:?}").into());
    }
    measure_mesh("mesh", &mesh);
    Ok(())
}

fn curve_record() -> Result<(), Box<dyn Error>> {
    use solidcore::eval::CurveEval;
    use solidcore_convert::{curve, record_curve};
    use solidcore_record::brep::{Curve, Frame, Surface};

    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    // The evaluable rows from solidcore-convert/tests/round_trip.rs::curves.
    let frame = Frame { origin: [1.5, -2.25, 3.125], x_axis: [0.6, 0.8, 0.0], y_axis: [0.0, 0.0, 1.0] };
    let points = vec![[0.0, 0.5, 1.0], [1.0, 1.5, 2.0], [-1.0, 0.25, 7.0]];
    let angles = [0.0, 0.37, FRAC_PI_2, PI, TAU];
    let cases = [
        ("line", Curve::Line { start: [0.1, 0.2, 0.3], end: [1.0, 2.0, 3.0] },
            [0.0, 0.25, 0.5, 0.75, 1.0]),
        ("circle", Curve::Circle { frame: frame.clone(), radius: 2.5 }, angles),
        ("ellipse", Curve::Ellipse { frame: frame.clone(), radii: [3.0, 1.25] }, angles),
        ("polyline", Curve::Polyline { points: points.clone() }, [0.0, 0.25, 1.0, 1.5, 2.0]),
        ("spline", Curve::Spline { knots: vec![0.0, 0.0, 0.5, 1.0, 1.0], points },
            [0.0, 0.25, 0.5, 0.75, 1.0]),
        ("rational", Curve::RationalSpline {
            knots: vec![0.0, 0.0, 1.0, 1.0],
            homogeneous: vec![[0.0, 0.5, 1.0, 1.0], [2.0, 3.0, 4.0, 2.0]],
        }, [0.0, 0.25, 0.5, 0.75, 1.0]),
    ];
    for (name, reference, samples) in cases {
        let converted = curve(&reference)?;
        if record_curve(converted.clone())? != reference {
            return Err(format!("SolidCore {name} did not round trip").into());
        }
        let evaluator = CurveEval::new(&converted)?;
        println!("{name}-round-trip\t1");
        for (index, t) in samples.into_iter().enumerate() {
            let (p, d) = evaluator.derivs(t).ok_or_else(|| format!("Cannot evaluate {name} at {t}"))?;
            println!("{name}-{index}\t{t:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}",
                p.x, p.y, p.z, d.x, d.y, d.z);
        }
    }
    let trace = Curve::SurfaceIntersection {
        surfaces: [
            Box::new(Surface::Plane { origin: [0.0, 1.0, 2.0], u_axis: [1.0, 0.0, 0.0], v_axis: [0.0, 1.0, 0.0] }),
            Box::new(Surface::Sphere { frame, radius: 2.0 }),
        ],
        leader: Box::new(Curve::Line { start: [0.1, 0.2, 0.3], end: [1.0, 2.0, 3.0] }),
        tolerance: 1e-6,
    };
    let converted = curve(&trace)?;
    if CurveEval::new(&converted).is_ok() || record_curve(converted)? != trace {
        return Err("SolidCore intersection conversion did not retain its line-leader record".into());
    }
    println!("surface-intersection-round-trip\t1");
    Ok(())
}

fn surface_record() -> Result<(), Box<dyn Error>> {
    use solidcore::eval::SurfaceEval;
    use solidcore_convert::{record_surface, surface};
    use solidcore_record::brep::{Curve, Frame, Surface};
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    // The evaluable rows from solidcore-convert/tests/round_trip.rs::surfaces.
    let planes = [[0.0, 0.0], [0.25, 0.75], [0.5, 0.25], [1.0, 0.0], [0.0, 1.0]];
    let frame = Frame {
        origin: [1.5, -2.25, 3.125], x_axis: [0.6, 0.8, 0.0], y_axis: [0.0, 0.0, 1.0],
    };
    let heights = [[0.0, 0.0], [0.37, 0.25], [FRAC_PI_2, 1.25], [PI, 2.5], [TAU, 3.0]];
    let grid = [[0.0, -1.0], [0.25, -0.5], [0.5, 0.0], [0.75, 1.0], [1.0, 2.0]];
    let profile = Curve::Line { start: [2.0, 0.0, 0.0], end: [3.0, 0.0, 1.0] };
    let placement = [
        [1.0, 2.0, 3.0, 4.0], [5.0, 6.0, 7.0, 8.0],
        [9.0, 10.0, 11.0, 12.0], [13.0, 14.0, 15.0, 16.0],
    ];
    let cases = [
        ("plane", Surface::Plane {
            origin: [0.0, 1.0, 2.0], u_axis: [1.0, 0.0, 0.0], v_axis: [0.0, 1.0, 0.0],
        }, planes),
        ("through-points", Surface::PlaneThrough {
            origin: [0.0; 3], u_point: [4.0, 0.0, 0.0], v_point: [0.0, 5.0, 0.0],
        }, planes),
        ("cylinder", Surface::Cylinder { frame: frame.clone(), radius: 2.0 }, heights),
        ("cone", Surface::Cone { frame: frame.clone(), radius_at_origin: 2.0, half_angle: 0.3 }, heights),
        ("sphere", Surface::Sphere { frame: frame.clone(), radius: 2.0 },
            [[0.0, -FRAC_PI_2], [0.37, -0.5], [FRAC_PI_2, 0.0], [PI, 0.5], [TAU, FRAC_PI_2]]),
        ("torus", Surface::Torus { frame, major_radius: 5.0, minor_radius: 1.0, tube_start: 0.5 },
            [[0.0, 0.0], [0.37, 0.4], [FRAC_PI_2, 1.2], [PI, 2.4], [TAU, TAU - 0.5]]),
        ("spline", Surface::Spline {
            u_knots: vec![0.0, 0.0, 1.0, 1.0], v_knots: vec![-1.0, -1.0, 0.0, 2.0, 2.0],
            points: vec![
                vec![[0.0, 0.0, 0.0], [0.0, 1.0, 0.1], [0.0, 2.0, 0.3]],
                vec![[1.0, 0.0, 0.5], [1.0, 1.0, 0.7], [1.0, 2.0, 1.1]],
            ],
        }, grid),
        ("rational", Surface::RationalSpline {
            u_knots: vec![0.0, 0.0, 1.0, 1.0], v_knots: vec![-1.0, -1.0, 0.0, 2.0, 2.0],
            homogeneous: vec![
                vec![[0.0, 0.0, 0.0, 1.0], [0.0, 0.5, 0.25, 0.5], [0.0, 2.0, 0.3, 1.0]],
                vec![[2.0, 0.0, 1.0, 2.0], [1.0, 1.0, 0.7, 1.0], [0.75, 1.5, 0.5, 0.75]],
            ],
        }, grid),
        ("revolution-angle-first", Surface::PlacedRevolution {
            profile: Box::new(profile.clone()), origin: [0.5, 0.0, 0.0], axis: [0.0, 0.0, 1.0],
            matrix: placement, forward: false,
        }, [[0.0, 0.0], [0.37, 0.25], [FRAC_PI_2, 0.5], [PI, 0.75], [TAU, 1.0]]),
        ("revolution-profile-first", Surface::PlacedRevolution {
            profile: Box::new(profile), origin: [0.0; 3], axis: [1.0, 0.0, 0.0],
            matrix: placement, forward: true,
        }, [[0.0, 0.0], [0.25, 0.37], [0.5, FRAC_PI_2], [0.75, PI], [1.0, TAU]]),
    ];
    for (name, reference, samples) in cases {
        let converted = surface(&reference)?;
        if record_surface(converted.clone())? != reference {
            return Err(format!("SolidCore {name} did not round trip").into());
        }
        let evaluator = SurfaceEval::new(&converted)?;
        println!("{name}-round-trip\t1");
        for (index, [u, v]) in samples.into_iter().enumerate() {
            let (point, du, dv) = evaluator.derivs(u, v).ok_or_else(|| format!("Cannot evaluate {name} at {u}, {v}"))?;
            print!("{name}-{index}\t{u:.17}\t{v:.17}");
            for vector in [point, du, dv] {
                print!("\t{:.17}\t{:.17}\t{:.17}", vector.x, vector.y, vector.z);
            }
            println!();
        }
    }

    let ball = Surface::BallPatch { center: [1.0, 2.0, 3.0], radius: 2.0 };
    let label = surface(&ball)?;
    if SurfaceEval::new(&label).is_ok() || record_surface(label)? != ball {
        return Err("SolidCore ball-patch label did not remain a label".into());
    }
    println!("ball-patch-round-trip\t1");
    Ok(())
}

fn surface_projection() -> Result<(), Box<dyn Error>> {
    use solidcore::eval::{Curve, Surface, SurfaceEval};
    use solidcore::math::Vec3;

    let revolution = SurfaceEval::new(&Surface::PlacedRevolution {
        profile: Box::new(Curve::Line { start: [3.0, 0.0, 0.0], end: [3.0, 0.0, 4.0] }),
        origin: [0.0; 3],
        axis: [0.0, 0.0, 1.0],
        matrix: [
            [1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0],
        ],
        forward: true,
    })?;
    // The four source inputs of eval/uv.rs::projects_points_back_to_their_parameters.
    for (i, uv) in [[0.1, 0.2], [0.5, 3.0], [0.9, 6.0], [0.0, 1.0]].into_iter().enumerate() {
        let target = revolution.point(uv).ok_or("Cannot evaluate the source point")?;
        project_sample(&format!("revolution-{i}"), &revolution, target, None, 1e-9)?;
    }
    println!("outside-limit\t{}", u8::from(revolution.project(Vec3::new(5.0, 0.0, 1.0), None, 1e-3).is_some()));

    let frame = Frame { origin: [0.0; 3], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] };
    let analytic = [
        ("plane", Surface::Plane {
            origin: [0.0, 0.0, 1.0], u_axis: [2.0, 0.0, 0.0], v_axis: [1.0, 1.0, 0.0],
        }, Vec3::new(1.25, 0.75, 3.0), None),
        ("cylinder", Surface::Cylinder { frame: frame.clone(), radius: 3.0 },
            Vec3::new(4.0, -3.0, 1.0), None),
        ("cone", Surface::Cone { frame: frame.clone(), radius_at_origin: 2.0, half_angle: 0.3 },
            Vec3::new(3.0, 4.0, 1.0), None),
        ("sphere-pole", Surface::Sphere { frame: frame.clone(), radius: 2.0 },
            Vec3::new(0.0, 0.0, 3.0), Some([1.3, 0.0])),
        ("torus", Surface::Torus { frame, major_radius: 5.0, minor_radius: 1.0, tube_start: 0.5 },
            Vec3::new(5.5, 2.0, 1.0), None),
    ];
    for (name, surface, target, hint) in analytic {
        project_sample(name, &SurfaceEval::new(&surface)?, target, hint, f64::INFINITY)?;
    }
    Ok(())
}

fn project_sample(name: &str, surface: &solidcore::eval::SurfaceEval, target: solidcore::math::Vec3,
    hint: Option<[f64; 2]>, limit: f64) -> Result<(), Box<dyn Error>>
{
    let uv = surface.project(target, hint, limit).ok_or_else(|| format!("Cannot project {name}"))?;
    let point = surface.point(uv).ok_or_else(|| format!("Cannot evaluate the projection of {name}"))?;
    let offset = point - target;
    let distance = offset.x.hypot(offset.y).hypot(offset.z);
    println!("{name}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{distance:.17}",
        target.x, target.y, target.z, uv[0], uv[1], point.x, point.y, point.z);
    Ok(())
}

fn curve_geometry() -> Result<(), Box<dyn Error>> {
    use solidcore::eval::{Curve, CurveEval, Frame, Surface};
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU};

    // The shapes and parameter rows of eval/tests.rs::curve_jets_are_exact_on_every_kind.
    let flat = Frame { origin: [1.0, 2.0, 3.0], x_axis: [0.6, 0.8, 0.0], y_axis: [-0.8, 0.6, 0.0] };
    let w = FRAC_1_SQRT_2;
    let leader = Curve::Polyline {
        points: (0..=12).map(|k| (k as f64 * TAU / 12.0).sin_cos())
            .map(|(s, c)| [4.1 * c, 4.1 * s, 3.2]).collect(),
    };
    let trace = Curve::SurfaceIntersection {
        surfaces: [
            Box::new(Surface::Plane { origin: [0.0, 0.0, 3.0], u_axis: [1.0, 0.0, 0.0], v_axis: [0.0, 1.0, 0.0] }),
            Box::new(Surface::Sphere {
                frame: Frame { origin: [0.0; 3], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] }, radius: 5.0,
            }),
        ],
        leader: Box::new(leader),
        tolerance: 1e-6,
    };
    let cases: [(&str, Curve, &[f64]); 5] = [
        ("circle", Curve::Circle { frame: flat.clone(), radius: 4.0 }, &[0.0, 0.7, 2.5, 5.9]),
        ("quarter-circle", Curve::RationalSpline {
            knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            homogeneous: vec![[2.0, 0.0, 0.0, 1.0], [2.0 * w, 2.0 * w, 0.0, w], [0.0, 2.0, 0.0, 1.0]],
        }, &[0.0, 0.3, 0.5, 1.0]),
        ("ellipse", Curve::Ellipse { frame: flat, radii: [10.0, 4.0] }, &[0.0, FRAC_PI_2]),
        ("line", Curve::Line { start: [0.0; 3], end: [1.0, 2.0, 3.0] }, &[0.4]),
        ("intersection", trace, &[0.0, 1.5, 4.25, 11.0]),
    ];
    for (name, curve, parameters) in cases {
        let evaluator = CurveEval::new(&curve)?;
        for (index, &t) in parameters.iter().enumerate() {
            let jet = evaluator.jet(t).ok_or_else(|| format!("Cannot compute {name} geometry at {t}"))?;
            print!("{name}-{index}\t{t:.17}");
            for vector in [jet.point, jet.tangent, jet.curvature] {
                print!("\t{:.17}\t{:.17}\t{:.17}", vector.x, vector.y, vector.z);
            }
            println!();
        }
    }

    let (reject_leader, reject_profile) = reject_deep_intersections()?;
    println!("nested-rejection\t{}\t{}", u8::from(reject_leader), u8::from(reject_profile));
    Ok(())
}

fn reject_deep_intersections() -> Result<(bool, bool), Box<dyn Error>> {
    use solidcore::eval::{Curve, CurveEval, Surface};

    let plane = || Box::new(Surface::Plane {
        origin: [0.0; 3], u_axis: [1.0, 0.0, 0.0], v_axis: [0.0, 1.0, 0.0],
    });
    let leaf = || Curve::Polyline { points: vec![[0.0; 3], [1.0, 0.0, 0.0]] };
    let (mut leader, mut profile) = (leaf(), leaf());
    for _ in 0..100_000 {
        leader = Curve::SurfaceIntersection { surfaces: [plane(), plane()], leader: Box::new(leader), tolerance: 1e-6 };
        profile = Curve::SurfaceIntersection {
            surfaces: [
                Box::new(Surface::PlacedRevolution {
                    profile: Box::new(profile), origin: [0.0; 3], axis: [0.0, 0.0, 1.0],
                    matrix: [
                        [1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0],
                    ],
                    forward: true,
                }),
                plane(),
            ],
            leader: Box::new(leaf()),
            tolerance: 1e-6,
        };
    }
    let (first, second, leader, profile) = std::thread::Builder::new().stack_size(256 * 1024)
        .spawn(move || (CurveEval::new(&leader).is_err(), CurveEval::new(&profile).is_err(), leader, profile))?
        .join().map_err(|_| "nested intersection evaluator panicked")?;

    // Release each record without using the recursive destructor on the full chain.
    let mut pending = vec![leader, profile];
    while let Some(curve) = pending.pop() {
        if let Curve::SurfaceIntersection { surfaces, leader, .. } = curve {
            pending.push(*leader);
            for surface in surfaces {
                if let Surface::PlacedRevolution { profile, .. } = *surface {
                    pending.push(*profile);
                }
            }
        }
    }
    Ok((first, second))
}

fn uv_record() -> Result<(), Box<dyn Error>> {
    use solidcore::eval::pcurve::eval_d1;
    use solidcore_convert::{curve2, frame, plane, record_curve2, record_frame, record_plane};
    use solidcore_record::brep::{Curve2, Frame};
    use solidcore_record::{Plane, Vec3};

    // The inputs of solidcore-convert/tests/round_trip.rs::pcurves_frames_and_planes_become_the_kernel_kinds_and_come_back.
    let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let cases = [
        ("uv-spline", Curve2::Spline { knots: knots.clone(), points: vec![[0.0, 0.5], [1.0, 2.0], [3.0, -1.0]] }),
        ("uv-rational", Curve2::RationalSpline { knots, homogeneous: vec![[1.0, 0.0, 1.0], [0.5, 0.25, 0.5], [0.0, 1.0, 1.0]] }),
    ];
    for (name, record) in cases {
        let kernel = curve2(&record);
        if record_curve2(kernel.clone()) != record {
            return Err(format!("SolidCore {name} did not round trip").into());
        }
        println!("{name}-round-trip\t1");
        for (i, t) in [0.0, 0.2, 0.5, 0.8, 1.0].into_iter().enumerate() {
            let (p, d) = eval_d1(&kernel, t).ok_or_else(|| format!("Cannot evaluate {name} at {t}"))?;
            println!("{name}-{i}\t{t:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}", p[0], p[1], d[0], d[1]);
        }
    }

    let stored_frame = Frame { origin: [1.5, -2.25, 3.125], x_axis: [0.6, 0.8, 0.0], y_axis: [0.0, 0.0, 1.0] };
    let kernel_frame = frame(&stored_frame);
    if record_frame(&kernel_frame) != stored_frame {
        return Err("SolidCore frame did not round trip".into());
    }
    let stored_plane = Plane {
        origin: Vec3::new(1.0, 2.0, 3.0), x: Vec3::new(0.0, 1.0, 0.0), y: Vec3::new(0.0, 0.0, 1.0),
    };
    let kernel_plane = plane(&stored_plane);
    if record_plane(&kernel_plane) != stored_plane {
        return Err("SolidCore sketch plane did not round trip".into());
    }
    for (name, converted) in [("frame", kernel_frame), ("plane", kernel_plane)] {
        print!("{name}");
        for axis in [converted.origin, converted.x_axis, converted.y_axis] {
            for value in axis {
                print!("\t{value:.17}");
            }
        }
        println!();
    }
    Ok(())
}

fn face_labels() -> Result<(), Box<dyn Error>> {
    use solidcore_record::brep::{Frame, Surface};

    // The sheet and four label cases from degenerate_cone_and_torus_labels_are_valid_only_with_their_form.
    let uv = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    let square = uv.map(|[u, v]| [u, v, 0.0]);
    let plane = Surface::Plane { origin: [0.0; 3], u_axis: [1.0, 0.0, 0.0], v_axis: [0.0, 1.0, 0.0] };
    let mut record = planar_sheet(plane, [[-10.0, 10.0], [-10.0, 10.0]], uv, square);
    let form = Surface::Spline {
        u_knots: vec![-10.0, -10.0, 10.0, 10.0],
        v_knots: vec![-10.0, -10.0, 10.0, 10.0],
        points: vec![vec![[-10.0, -10.0, 0.0], [-10.0, 10.0, 0.0]], vec![[10.0, -10.0, 0.0], [10.0, 10.0, 0.0]]],
    };
    let frame = Frame { origin: [1.0, 2.0, 3.0], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] };
    let cases = [
        ("limiting-cone", Surface::Cone { frame: frame.clone(), radius_at_origin: 2.0, half_angle: 1e-13 }),
        ("zero-angle-cone", Surface::Cone { frame: frame.clone(), radius_at_origin: 2.0, half_angle: 0.0 }),
        ("spindle-torus", Surface::Torus { frame: frame.clone(), major_radius: 1.0, minor_radius: 2.0, tube_start: 0.0 }),
        ("horn-torus", Surface::Torus { frame, major_radius: 2.0, minor_radius: 2.0, tube_start: 0.0 }),
    ];
    for (name, label) in cases {
        record.faces[0].surface = label;
        record.faces[0].nurbs = Some(form.clone());
        record.faces[0].domain = [[-10.0, 10.0], [-10.0, 10.0]];
        let with_form = record.validate().is_ok();
        record.faces[0].domain = [[0.0, 1.0], [0.0, 1.0]];
        let with_modeled_domain = record.validate().is_ok();
        record.faces[0].nurbs = None;
        let without_form = record.validate().is_ok();
        println!("{name}\t{}\t{}\t{}", u8::from(with_form), u8::from(with_modeled_domain), u8::from(without_form));
    }
    Ok(())
}

fn planar_face() -> Result<(), Box<dyn Error>> {
    use solidcore::eval::SurfaceEval;
    use solidcore_convert::{brep::to_kernel_body, surface};
    use solidcore_record::brep::Surface;

    // A geometrically consistent extension of solidcore-record/src/brep/tests.rs::sheet.
    let origin = [4.0, -2.0, 1.0];
    let cases = [
        ("axes", Surface::Plane { origin, u_axis: [2.0, 0.0, 0.0], v_axis: [0.0, 3.0, 4.0] }),
        ("points", Surface::PlaneThrough { origin, u_point: [6.0, -2.0, 1.0], v_point: [5.0, 1.0, 5.0] }),
    ];
    let domain = [[-2.0, 3.0], [-1.0, 4.0]];
    let uv = [[-1.0, 0.0], [2.0, 0.0], [2.0, 2.0], [-1.0, 2.0]];
    for (name, plane) in cases {
        let kernel_plane = surface(&plane)?;
        let evaluator = SurfaceEval::new(&kernel_plane)?;
        let xyz = uv.map(|[u,v]| {
            let (p, _, _) = evaluator.derivs(u, v).expect("trim vertex on an affine plane");
            [p.x, p.y, p.z]
        });
        let record = planar_sheet(plane, domain, uv, xyz);
        record.validate()?;
        for (index, [u, v]) in [[-2.0, -1.0], [0.25, 0.75], [3.0, 4.0]].into_iter().enumerate() {
            let (p, du, dv) = evaluator.derivs(u, v).ok_or("plane evaluation failed")?;
            println!("{name}-{index}\t{u:.17}\t{v:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}",
                p.x, p.y, p.z, du.x, du.y, du.z, dv.x, dv.y, dv.z);
        }
        let mut kernel = Kernel::default();
        match to_kernel_body(&mut kernel, &record, false) {
            Ok(mut body) => {
                let area = brep_area(&kernel, &mut body, 1e-7).map_err(|e| format!("sheet area: {e:?}"))?;
                let (restored, _) = to_record(&mut kernel, &mut body)?;
                println!("{name}-body\t1\t{}\t{}\t{}\t{area:.17}",
                    restored.vertices.len(), restored.edges.len(), restored.faces.len());
            }
            Err(e) if name == "points" && e.to_string().contains("axes are not square") => println!("{name}-body\t0"),
            Err(e) => return Err(e.into()),
        }
        let (planned, stats) = plan(&record, &MeshTolerance::chord(0.005), 15.0)?;
        let (mesh, refused) = planned.welded()?;
        if !stats.unmeshed.is_empty() || !refused.is_empty() {
            return Err(format!("Unmeshed plane: {:?}, {refused:?}", stats.unmeshed).into());
        }
        measure_mesh(&format!("{name}-mesh"), &mesh);
    }
    Ok(())
}

fn planar_sheet(
    surface: solidcore_record::brep::Surface, domain: [[f64; 2]; 2], uv: [[f64; 2]; 4], xyz: [[f64; 3]; 4],
) -> solidcore_record::brep::Brep {
    use solidcore_record::brep::{
        Brep, Curve, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace, Region, Shell, Vertex, VERSION,
    };
    Brep {
        version: VERSION,
        tolerance: 1e-7,
        regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }], wires: vec![] }],
        vertices: xyz.into_iter().map(|point| Vertex { point, tolerance: 1e-7 }).collect(),
        edges: (0..4).map(|i| Edge {
            nurbs: None,
            curve: Curve::Line { start: xyz[i], end: xyz[(i + 1) % 4] },
            interval: [0.0, 1.0],
            vertices: [i as u32, ((i + 1) % 4) as u32],
            tolerance: 1e-7,
            uses: vec![EdgeUseRef { face: 0, r#loop: 0, position: i as u32, upper: false }],
        }).collect(),
        faces: vec![Face {
            surface, nurbs: None, domain,
            loops: vec![Loop::Edges { edges: (0..4).map(|i| OrientedEdge {
                edge: i as u32, forward: true,
                pcurve: Curve2::Spline { knots: vec![0.0, 0.0, 1.0, 1.0], points: vec![uv[i], uv[(i + 1) % 4]] },
            }).collect() }],
        }],
    }
}

fn measure_mesh(name: &str, mesh: &WeldedMesh) {
    let mut edge_uses = BTreeMap::<(u32, u32), (usize, i32)>::new();
    let mut area = 0.0;
    let mut volume = 0.0;
    for &[i, j, k] in &mesh.triangles {
        let [a, b, c] = [i, j, k].map(|index| {
            let p = mesh.positions[index as usize];
            [p.x, p.y, p.z]
        });
        let normal = cross(sub(b, a), sub(c, a));
        area += dot(normal, normal).sqrt() / 2.0;
        volume += dot(a, cross(b, c)) / 6.0;
        for (from, to) in [(i, j), (j, k), (k, i)] {
            let edge = edge_uses.entry((from.min(to), from.max(to))).or_default();
            edge.0 += 1;
            edge.1 += if from < to { 1 } else { -1 };
        }
    }
    let open = edge_uses.values().filter(|(count, _)| *count == 1).count();
    let bad = edge_uses.values().filter(|(count, order)| *count > 2 || (*count == 2 && *order != 0)).count();
    let euler = mesh.positions.len() as isize - edge_uses.len() as isize + mesh.triangles.len() as isize;
    println!("{name}\t{}\t{}\t{open}\t{bad}\t{euler}\t{area:.17}\t{volume:.17}",
        mesh.positions.len(), mesh.triangles.len());
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}
