use solidcore::query::api_queries::point_set_summary;

mod point_set_summary_fixture;

fn main() {
    point_set_summary_fixture::run(|_, _| {});
}
