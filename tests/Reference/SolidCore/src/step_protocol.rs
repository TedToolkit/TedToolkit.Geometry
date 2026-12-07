use solidcore_record::step::protocol::{Protocol, declared};
use std::collections::BTreeMap;

const CASES: &str = include_str!("../../Step/step_protocol_cases.json");
const AP242: &str = "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF";

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut cases: BTreeMap<String, Vec<String>> = serde_json::from_str(CASES)?;
    cases.insert("last-allowed".into(), with_late_schema(15));
    cases.insert("over-schema-limit".into(), with_late_schema(16));
    cases.insert("over-arc-limit".into(), vec![format!("{AP242} {{ {} }}", "1 ".repeat(100))]);
    cases.insert("long-unicode".into(), vec![format!("{}terminal", "é漢🙂".repeat(32))]);
    for (name, schemas) in cases {
        let result = declared(&schemas);
        let (protocol, edition) = match result.protocol {
            Protocol::Ap203 => (203, 0),
            Protocol::Ap214 => (214, 0),
            Protocol::Ap242(edition) => (242, edition.map_or(0, |value| value.number())),
            Protocol::Unknown => (0, 0),
        };
        let display = result.protocol.to_string();
        print!("{name}\t{protocol}\t{edition}\t{}", display.len());
        for byte in display.bytes().chain(result.warning.iter().flat_map(|warning| warning.bytes())) {
            print!("\t{byte}");
        }
        println!();
    }
    Ok(())
}

fn with_late_schema(count: usize) -> Vec<String> {
    let mut result = vec!["UNKNOWN".to_string(); count];
    result.push("AUTOMOTIVE_DESIGN".into());
    result
}
