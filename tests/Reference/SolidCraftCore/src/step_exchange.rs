use std::{env, error::Error, fs, path::PathBuf};

#[path = "../../SolidCore/src/step_exchange.rs"]
mod exchange;

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = env::args_os().skip(1);
    let source = args.next().map_or_else(
        || PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../externals/solidcraft/solidcore"),
        PathBuf::from,
    );
    if args.next().is_some() {
        return Err("usage: step-exchange [SolidCore source directory]".into());
    }
    let cylinder = fs::read_to_string(
        source.join("crates/solidcore-step/tests/fixtures/closed-spline-cylinder.step"),
    )?;
    let assembly =
        fs::read_to_string(source.join("crates/solidcore-ops/tests/data/assembly_extract.stp"))?;
    exchange::run(&cylinder, &assembly)
}
