use serde_json::json;
use solidcore_ops::{
    Error,
    affine::chord_coordinates,
    dxf::{
        export::transform_anchor,
        import::{EllipseSupport, collapsed_coordinate, ellipse_support, scale_point, scale_value},
    },
};

#[path = "../../SolidCore/src/planar_import_fixture.rs"]
mod fixture;

fn main() {
    // The fixture writes all four numeric rows together. Write the typed results afterwards
    // so a refusal cannot interrupt the tab-separated chord row.
    let mut refusals = Vec::new();
    fixture::run(|index, error| {
        let detail = match error {
            Error::Refused { operation, reason } => json!({
                "index": index, "kind": "Refused", "operation": operation, "reason": reason,
            }),
            Error::Status(status) => json!({
                "index": index, "kind": "Status", "status": status,
            }),
            other => json!({
                "index": index, "kind": format!("{other:?}"), "message": other.to_string(),
            }),
        };
        refusals.push(detail);
    });
    let details = json!(refusals);
    println!("record\tchord-refusals\t{details}");
}
