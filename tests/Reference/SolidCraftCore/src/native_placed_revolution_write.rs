//! Replays the placed-revolution reference through the pinned native codec.

use serde_json::{Value, json};
use solidcore_record::{
    brep::{self, Brep, envelope},
    native::{self, Runtime, Saved},
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let source = include_str!("../../native_geometry_import.solidcore.json");
    let fixture: Value = serde_json::from_str(source)?;
    let mut solid: Brep = serde_json::from_value(fixture["records"]["placed-body"].clone())?;
    solid.version = brep::VERSION;
    let saved = Saved {
        solid,
        metadata: envelope::Metadata {
            version: envelope::VERSION,
            color: None,
            paint: None,
            boundaries: None,
            face_sources: None,
            history: None,
            preserve_boundaries: true,
        },
        runtime: Runtime { size: 0., coarse_missing: None },
    };
    let bytes = native::encode(&saved)?;
    let replay = native::decode(&bytes)?;
    assert_eq!(native::encode(&replay)?, bytes);
    println!("{}", json!({ "observations": {}, "records": { "placed-body": replay.solid } }));
    Ok(())
}
