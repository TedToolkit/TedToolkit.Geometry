use serde_json::json;
use solidcore::error::SolidError;
use std::{error::Error, iter};

#[path = "../../SolidCore/src/hollow_cylinder.rs"]
mod fixture;

fn main() -> Result<(), Box<dyn Error>> {
    fixture::run(|error| {
        let causes: Vec<_> = iter::successors(Some(error), |error| SolidError::cause(error))
            .map(|error| {
                json!({
                    "kind": format!("{:?}", error.kind()),
                    "operation": error.operation(),
                    "reason": error.failure().map(|failure| format!("{:?}", failure.reason)),
                })
            })
            .collect();
        println!("record\tprimitive-refusal\t{}", json!({ "causes": causes }));
    })
}
