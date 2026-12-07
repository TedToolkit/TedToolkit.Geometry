use std::{env, fs, path::PathBuf};

fn main() {
    if env::var_os("CARGO_FEATURE_IMPRINT_END_REFERENCE").is_some() {
        let path = PathBuf::from("../../../.reference/solidcore-legacy/crates/solidcore/src/topology/proto_topology/p2/imprint_ends.rs");
        println!("cargo:rerun-if-changed={}", path.display());
        let source = fs::read_to_string(path).expect("read the pinned imprint continuation");
        let move_endpoint = section(&source, "fn curve_with_end_point(", "/// `sm_CreateExactlyExtendedCurve`");
        let continuation = section(&source, "fn extended_curve(", "#[cfg(test)]").replace("crate::", "solidcore::");
        let tolerance = section(&source, "const ANALYTIC_TOL_SCALE:", "impl<O: ClassObject>");
        let out = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));
        fs::write(out.join("imprint_end_continuation.rs"), format!("{tolerance}\n{move_endpoint}\n{continuation}"))
            .expect("write the pinned imprint continuation");
    }
    if env::var_os("CARGO_FEATURE_CURVED_STRIP_REFERENCE").is_some() {
        emit_curved_strip_source();
    }
    if env::var_os("CARGO_FEATURE_PLANAR_STRIP_REFERENCE").is_some() {
        let path = PathBuf::from("../../../.reference/solidcore-legacy/crates/solidcore/src/boolean/topology_intersector/coincident_strip.rs");
        println!("cargo:rerun-if-changed={}", path.display());
        let source = fs::read_to_string(path).expect("read the pinned planar strip");
        let plane = section(&source, "/// Origin and unit normal of a planar face", "/// The contact points of the coincident strips");
        let side = section(&source, "fn band_offset(", "#[cfg(test)]");
        let output = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));
        fs::write(output.join("planar_boolean_strips.rs"), format!("{plane}\n{side}"))
            .expect("write the pinned strip decisions");
    }
    if env::var_os("CARGO_FEATURE_TANGENT_CONTACT_REFERENCE").is_some() {
        emit_tangent_contact_source();
    }
    if env::var_os("CARGO_FEATURE_SINGULAR_SPLIT_REFERENCE").is_some() {
        emit_singular_split_source();
    }
    if env::var_os("CARGO_FEATURE_ROLLOVER_CLASS_REFERENCE").is_some() {
        let path = PathBuf::from("../../../.reference/solidcore-legacy/crates/solidcore/src/blend/fillet_executive/session/classification.rs");
        println!("cargo:rerun-if-changed={}", path.display());
        let source = fs::read_to_string(path).expect("read the pinned rail classification provider");
        let objects = section(&source, "use crate::blend::fillet_classification", "/// Live retained corner resolution");
        let output = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));
        fs::write(output.join("rail_class_objects.rs"), objects.replace("crate::", "solidcore::"))
            .expect("write the pinned rail classification provider");
    }
    if env::var_os("CARGO_FEATURE_SSI_FIELD_REFERENCE").is_some() {
        emit_sweep_source();
        emit_directional_source();
        emit_algebraic_source();
    }
    if env::var_os("CARGO_FEATURE_SSI_ARC_REFERENCE").is_none() {
        return;
    }
    // Compile the private pinned routines verbatim without editing the submodule.
    let path = PathBuf::from("../../../.reference/solidcore-legacy/crates/ssi/src/intersect.rs");
    println!("cargo:rerun-if-changed={}", path.display());
    let source = fs::read_to_string(path).expect("read the pinned SSI source");
    let start = source.find("fn unfolded(").expect("find unfolded");
    let tail = &source[start..];
    let end = tail.find("#[cfg(test)]").expect("find the tail of arc assembly");
    let output = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));
    fs::write(output.join("ssi_arc_assembly.rs"), &tail[..end]).expect("write the reference source");
}

fn emit_curved_strip_source() {
    let root = PathBuf::from("../../../.reference/solidcore-legacy/crates/solidcore/src");
    let read = |file: &str| {
        let path = root.join(file);
        println!("cargo:rerun-if-changed={}", path.display());
        fs::read_to_string(path).expect("read the pinned curved strip source")
    };
    let strips = read("boolean/topology_intersector/curved_strip.rs");
    let implicit = read("surface/implicit.rs").replace("\r\n", "\n");
    let curves = read("nurbs/nurbs_crv.rs");
    let surfaces = read("nurbs/srf_tool/p1.rs");
    let sections = [
        section(&strips, "#[derive(Clone, Copy, Debug)]", "/// [`EndOn`] of a point classification"),
        section(&strips, "fn event_in_piece(", "/// The UV point of a UV curve"),
        section(&strips, "fn within(", "/// Whether the 3D curve"),
        section(&strips, "const PIECES:", "/// The boxes of the hulls"),
        section(&strips, "fn union(", "/// An edge E the strip may lie beside"),
        section(&strips, "fn net_bound_over(", "/// Whether edge `e`'s UV trim"),
        section(&surfaces, "pub(crate) fn snap(", "/// Extracts the patch"),
        section(&curves, "pub(crate) fn nonempty_spans(", "/// The box of a set of points"),
        section(&curves, "pub(crate) fn is_clamped(", "#[cfg(test)]"),
        section(&implicit, "#[derive(Debug, Clone, PartialEq)]\nstruct BPoly", "/// Whether `form` lies on `a`"),
        section(&implicit, "fn bezier_residual<", "fn bezier_on<"),
        section(&implicit, "pub(crate) fn off_surface_bound(", "pub(crate) const OP_EXACT:"),
    ];
    let source = sections.join("\n")
        .replace("crate::", "solidcore::")
        .replace("fn snap(", "fn patch_snap(")
        .replace(".ok_or_else(|| SolidError::surface_failed(OP, \"the B-spline surface has no NURB\"))?",
            ".expect(\"the reference fixture has NURB data\")");
    let output = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));
    fs::write(output.join("curved_boolean_strips.rs"), source).expect("write the pinned curved strip decisions");
}

fn emit_tangent_contact_source() {
    let root = PathBuf::from("../../../.reference/solidcore-legacy/crates/solidcore/src");
    let tracer_path = root.join("intersect/surface_intersector/tangent_tracer.rs");
    let nodes_path = root.join("intersect/surface_intersector/tangent_curves.rs");
    let rounding_path = root.join("surface/surface/p8.rs");
    let advanced_path = root.join("intersect/adv_surface_intersector.rs");
    let global_path = root.join("intersect/surface_intersector/p5.rs");
    let boundary_path = root.join("intersect/surface_intersector/p3.rs");
    let starts_path = root.join("intersect/surface_intersector/p1.rs");
    for path in [&tracer_path, &nodes_path, &rounding_path, &advanced_path, &global_path, &boundary_path, &starts_path] {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    let tracer = fs::read_to_string(tracer_path).expect("read the pinned tangent solver");
    let nodes = fs::read_to_string(nodes_path).expect("read the pinned tangent nodes");
    let rounding = fs::read_to_string(rounding_path).expect("read the pinned point-rounding bound");
    let advanced = fs::read_to_string(advanced_path).expect("read the pinned self-intersection guard");
    let global = fs::read_to_string(global_path).expect("read the pinned self-intersection regressions");
    let boundary = fs::read_to_string(boundary_path).expect("read the pinned boundary reconciliation");
    let starts = fs::read_to_string(starts_path).expect("read the pinned traced-end start cleanup");
    let solver = section(&tracer, "use std::cell::Cell;", "#[cfg(test)]")
        .replace("use crate::geom::certified::next_up;", "")
        .replace("use crate::surface::surface::p8::point_rounding;", "")
        .replace("crate::profile::profile_scope!(k, \"intersect::ssi::tangent_march\");", "")
        .replace("crate::profile::profile_count!(k, MarchSteps, 1);", "")
        .replace("e.is_unported_or_cancelled()", "propagate(&e)")
        .replace("crate::", "solidcore::");
    let pass = section(&nodes, "use crate::curve::curve::Curve;", "#[cfg(test)]")
        .replace("use crate::error::{ignored, Result};", "use super::{ignored, propagate};\nuse solidcore::error::Result;")
        .replace("use crate::intersect::surface_intersector::tangent_tracer::{", "use super::{")
        .replace("e.is_unported_or_cancelled()", "propagate(&e)")
        .replace("crate::", "solidcore::");
    let bound = section(&rounding, "fn net_point_rounding(", "/// `SM_CURVE_ENABLE_OUTOFBOUNDS`");
    let guard = section(&advanced, "pub(crate) fn trivial_solution_in_both_domains(", "/// The WR-79 fix's");
    let eight = section(&global, "fn figure_eight_ribbon(", "/// Whether `c` is a vertical line");
    let folded = section(&global, "fn swallowtail_ribbon(", "/// A surface folded back on itself (#18930)");
    let defer = section(&boundary, "pub(crate) fn add_deferred_touching_points(", "/// The tail of a boundary point solution")
        .replace("e.is_unported_or_cancelled()", "super::propagate(&e)");
    let chord = section(&boundary, "fn euclidean(piece:", "#[cfg(test)]");
    let touch = section(&boundary, "pub(crate) fn push_touching_curve(", "/// The working lists");
    let record = section(&boundary, "pub(crate) struct DeferredTouching", "#[cfg(test)]");
    let consume = section(&starts, "pub(crate) fn remove_end_tangent_clusters(", "/// Appends point");
    let output = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));
    fs::write(output.join("tangent_contacts.rs"), format!("{solver}\n{bound}"))
        .expect("write the pinned tangent contact routines");
    fs::write(output.join("tangent_curve_pass.rs"), pass).expect("write the pinned tangent curve pass");
    fs::write(output.join("tangent_self_domain_guard.rs"),
        format!("struct SelfDomainGuard<'s> {{ base: SurfaceIntersector<'s> }}\nimpl SelfDomainGuard<'_> {{ {guard} }}\n"))
        .expect("write the pinned self-intersection guard");
    fs::write(output.join("self_intersection_ribbons.rs"), format!("{eight}\n{folded}").replace("crate::", "solidcore::"))
        .expect("write the pinned self-intersection regression surfaces");
    fs::write(output.join("boundary_reconciliation.rs"),
        format!("{record}\n{touch}\n{chord}\nimpl BoundaryPass<'_> {{ {defer} }}\n"))
        .expect("write the pinned boundary reconciliation");
    fs::write(output.join("boundary_end_clusters.rs"), format!("impl EndClusterPass<'_> {{ {consume} }}\n"))
        .expect("write the pinned traced-end start cleanup");
}

fn emit_singular_split_source() {
    let root = PathBuf::from("../../../.reference/solidcore-legacy/crates/solidcore/src");
    let split_path = root.join("intersect/surface_intersector/singular_splits.rs");
    let curve_path = root.join("nurbs/b_spline_curve_n_lib.rs");
    for path in [&split_path, &curve_path] {
        println!("cargo:rerun-if-changed={}", path.display());
    }
    let source = fs::read_to_string(split_path).expect("read the pinned singular splitter");
    let curve = fs::read_to_string(curve_path).expect("read the pinned restriction certificate");
    let split = section(&source, "use crate::blend::", "#[cfg(test)]")
        .replace("use crate::nurbs::b_spline_curve_n_lib::piece_moves_at_most;", "")
        .replace("{ignored, Result, SolidError}", "{Result, SolidError}")
        .replace("crate::", "solidcore::").replace(".nurb.as_ref()?", ".gw_nurb()?");
    let certificate = section(&curve, "/// The control points of the non-rational", "/// A copy of the NURB of")
        .replace("&Curve", "&NurbCurve").replace(".nurb.as_ref()?", ".gw_nurb()?");
    let output = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));
    fs::write(output.join("singular_surface_split.rs"), format!("{split}\n{certificate}"))
        .expect("write the pinned singular splitter");
}

fn emit_algebraic_source() {
    let path = PathBuf::from("../../../.reference/solidcore-legacy/crates/ssi/src/algebraic.rs");
    println!("cargo:rerun-if-changed={}", path.display());
    let source = fs::read_to_string(path).expect("read the pinned algebraic fitter");
    let fitter = section(&source, "/// An implicit polynomial", "#[cfg(test)]").replace("Bern::sum(", "sum(");
    let output = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));
    fs::write(output.join("ssi_algebraic.rs"), fitter).expect("write the algebraic reference source");
}

fn emit_directional_source() {
    let path = PathBuf::from("../../../.reference/solidcore-legacy/crates/ssi/src/taylor.rs");
    println!("cargo:rerun-if-changed={}", path.display());
    let source = fs::read_to_string(path).expect("read the pinned directional solver");
    let ray = section(&source, "/// Solves J x = r", "/// B's (u, v) and λ about");
    let polish = section(&source, "/// The point of A's piece nearest", "/// The unit normal of a piece");
    let separation = section(&source, "/// A power series in", "/// A local field on a cell");
    let local_field = section(&source, "/// A local field on a cell", "/// The point of A's piece nearest")
        .replace("Bern::sum(", "sum(");
    let output = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));
    fs::write(output.join("ssi_directional.rs"), format!("{ray}\n{polish}"))
        .expect("write the directional reference source");
    fs::write(output.join("ssi_separation_series.rs"), separation).expect("write the pinned separation series source");
    fs::write(output.join("ssi_local_field.rs"), local_field).expect("write the pinned local field source");
}

fn emit_sweep_source() {
    let path = PathBuf::from("../../../.reference/solidcore-legacy/crates/ssi/src/trace2d.rs");
    println!("cargo:rerun-if-changed={}", path.display());
    let source = fs::read_to_string(path).expect("read the pinned field solver");
    let evaluation = section(&source, "/// One arc in a monotone cell", "/// The 3D size of a cell");
    let sweep = section(&source, "fn sweep_cell(", "/// Turning sweeps into curve points");
    let cells = section(&source, "/// A cell of a piece's square", "/// A cell's critical point of g");
    let critical = section(&source, "/// A cell's critical point of g", "/// A tangent curve across a cell")
        .replace("Bern::sum(", "sum(");
    let edges = section(&source, "/// The deepest cells whose edges are tried as zero edges", "/// The arcs of a monotone cell");
    let field_path = PathBuf::from("../../../.reference/solidcore-legacy/crates/ssi/src/field.rs");
    println!("cargo:rerun-if-changed={}", field_path.display());
    let field = fs::read_to_string(field_path).expect("read pinned Bernstein helpers");
    let halves = section(&field, "/// One de Casteljau level", "impl Bern {")
        .replace("Cell::from_mut(", "std::cell::Cell::from_mut(");
    let split = section(&field, "/// A one-variable Bernstein polynomial's halves", "/// How a piece stands to an analytic surface");
    let sum = section(&field, "pub(crate) fn sum(", "/// The largest coefficient's magnitude");
    let output = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));
    fs::write(output.join("ssi_monotone_sweep.rs"), format!("{evaluation}\n{sweep}"))
        .expect("write the reference source");
    fs::write(output.join("ssi_critical_cells.rs"), format!("{cells}\n{critical}\n{edges}\n{halves}\n{split}\n{sum}"))
        .expect("write the critical cell reference source");
}

fn section<'a>(source: &'a str, start: &str, end: &str) -> &'a str {
    let tail = &source[source.find(start).expect("find the private section")..];
    &tail[..tail.find(end).expect("find the end of the private section")]
}
