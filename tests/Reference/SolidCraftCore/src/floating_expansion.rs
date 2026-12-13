use solidcore::math;

#[path = "../../../../externals/solidcraft/solidcore/crates/solidcore/src/geom/expansion.rs"]
#[allow(dead_code)]
mod expansion;

#[path = "../../SolidCore/src/floating_expansion_fixture.rs"]
mod floating_expansion_fixture;

fn main() {
    floating_expansion_fixture::run();
}
