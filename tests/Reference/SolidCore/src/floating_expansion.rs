use solidcore::math;

#[path = "../../../../.reference/solidcore-legacy/crates/solidcore/src/geom/expansion.rs"]
mod expansion;

mod floating_expansion_fixture;

fn main() {
    floating_expansion_fixture::run();
}
