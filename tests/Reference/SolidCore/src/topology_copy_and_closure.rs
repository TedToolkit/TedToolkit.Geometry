use solidcore::{Result, topology::brep::validation::Soundness};

mod topology_copy_and_closure_fixture;

fn main() -> Result<()> {
    topology_copy_and_closure_fixture::run()
}

fn is_sound(result: &Soundness) -> bool {
    result.sound()
}
