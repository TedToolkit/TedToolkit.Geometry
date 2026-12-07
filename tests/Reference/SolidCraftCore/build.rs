use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    // This routine is private in solidcore-tess. Compile its pinned body verbatim.
    let cdt = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap())
        .join("../../../externals/solidcraft/solidcore/crates/solidcore-tess/src/mesher/cdt.rs");
    println!("cargo:rerun-if-changed={}", cdt.display());
    let contents = fs::read_to_string(cdt).expect("read pinned chart triangulator");
    let start = contents.find("/// A display-only subdivision of an existing bounded UV triangulation.")
        .expect("find pinned constraint arrangement");
    let rest = &contents[start..];
    let end = rest.find("fn poly_bbox(").expect("find end of pinned constraint arrangement");
    let output = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("constrain_existing.rs");
    fs::write(output, &rest[..end]).expect("write private native probe source");
}
