use solidcore_ops::import_geometry::{
    EllipseSupport, chord_coordinates, collapsed_coordinate, ellipse_support, scale_point, scale_value, transform_anchor,
};

mod planar_import_fixture;

fn main() {
    planar_import_fixture::run(|_, _| {});
}
