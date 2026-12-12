use serde_json::json;
use solidcore::{SolidError, math::centroid_and_mean_radius as point_set_summary};

#[path = "../../SolidCore/src/point_set_summary_fixture.rs"]
mod fixture;

fn main() {
    fixture::run(|name, error| {
        let detail = match error {
            SolidError::InvalidInput { operation, reason } => json!({
                "kind": "InvalidInput", "operation": operation, "reason": reason,
            }),
            other => json!({
                "kind": format!("{:?}", other.kind()),
                "operation": other.operation(),
                "message": other.to_string(),
            }),
        };
        println!("record\t{name}-refusal\t{detail}");
    });
}
