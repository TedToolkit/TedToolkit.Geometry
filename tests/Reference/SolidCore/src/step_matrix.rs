use solidcore::geom::step_matrix::{IDENTITY, Matrix4, concat, frame_matrix, inverse, operator_matrix};

fn main() {
    let mut translation = IDENTITY;
    translation[3] = [2., -3., 0.5, 1.];
    observe("identity-inverse", inverse(&IDENTITY).unwrap());
    observe("translation-product", concat(&translation, &inverse(&translation).unwrap()));
    let origin = [1., 2., 3.];
    let default = frame_matrix(origin, None, None).unwrap();
    let tilted = frame_matrix(origin, Some([1., 2., 3.]), Some([2., -4., 1.])).unwrap();
    observe("default-placement", default);
    observe("tilted-placement", tilted);
    observe("fallback-placement", frame_matrix(origin, Some([3., 0., 1.]), None).unwrap());
    observe("nonuniform", operator_matrix(None, None, None, [0.; 3], Some(2.), Some(3.), None).unwrap());
    let shear = operator_matrix(Some([2., 1., 0.]), Some([0., 3., 0.]), None, origin,
        Some(2.), None, Some(-4.)).unwrap();
    observe("shear", shear);
    observe("shear-inverse", inverse(&shear).unwrap());
    observe("product", concat(&tilted, &shear));
    let small = operator_matrix(None, None, None, origin, Some(1e-6), None, None).unwrap();
    observe("small-inverse", inverse(&small).unwrap());
    let singular = operator_matrix(None, Some([1., 0., 0.]), None, origin, None, None, None).unwrap();
    println!("refusals\t{}\t{}\t{}\t{}", u8::from(inverse(&singular).is_none()),
        u8::from(frame_matrix(origin, Some([1., 0., 0.]), Some([2., 0., 0.])).is_none()),
        u8::from(operator_matrix(None, None, None, origin, Some(0.), None, None).is_none()),
        u8::from(operator_matrix(None, None, Some([0.; 3]), origin, None, None, None).is_none()));
}

fn observe(name: &str, matrix: Matrix4) {
    print!("{name}");
    for coefficient in matrix.into_iter().flatten() {
        print!("\t{coefficient:.17e}");
    }
    println!();
}
