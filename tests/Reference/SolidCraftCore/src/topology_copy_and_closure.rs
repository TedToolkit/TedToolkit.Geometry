use solidcore::{Result, topology::brep::validation::Soundness};

#[path = "../../SolidCore/src/topology_copy_and_closure_fixture.rs"]
mod fixture;

fn main() -> Result<()> {
    fixture::run()
}

fn is_sound(result: &Soundness) -> bool {
    // The fixture measures the body as it is, with no requirement that it stay solid.
    result.sound(false)
}
