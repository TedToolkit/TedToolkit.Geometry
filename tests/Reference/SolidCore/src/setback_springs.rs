// Replays the pinned spring.rs support and tangency regressions.
use super::setback_corner::emit_refusal;
use solidcore::{
    blend::blend_setback::{Face, FaceKind, SpringCurve, spring_curve},
    math::{Point3, Vec3},
};
use std::error::Error;

pub(super) fn emit_fixture() -> Result<(), Box<dyn Error>> {
    let axis = Vec3::new(0., 0., 1.);
    let plane = Face::plane(Point3::new(0., 0., 1.), axis);
    let p = Point3::new(0., 0., 1.);
    let q = Point3::new(3., 2., 1.);
    let tp = Vec3::new(1., 0.2, 0.).unitize()?;
    let tq = Vec3::new(0.2, 1., 0.).unitize()?;
    emit("plane", plane, p, tp, q, tq)?;
    for (kind, name, radius, slope, h0, rise) in [
        (FaceKind::Cylinder, "cylinder", 10., 0., 2., 1.),
        (FaceKind::Cone, "cone", 0., 0.5, 6., 2.),
    ] {
        let origin = Point3::new(4., -6., 3.);
        let face = Face { kind, point: origin, axis, radius, slope, ..Face::default() };
        let position = |s: f64| {
            let (sine, cosine) = (0.3 + 0.6 * s).sin_cos();
            let height = h0 + rise * s + 0.5 * s * (1. - s);
            let r = radius + slope * height;
            origin + Vec3::new(r * cosine, r * sine, height)
        };
        emit_authored(name, face, position)?;
    }
    let center = Point3::new(-4., 2., 3.);
    let sphere = Face { point: center, kind: FaceKind::Sphere, radius: 10., ..Face::default() };
    emit_authored("sphere", sphere, |s| {
        let (sin_t, cos_t) = (0.3 + 0.6 * s).sin_cos();
        let (sin_f, cos_f) = (0.2 + 0.3 * s + 0.2 * s * (1. - s)).sin_cos();
        center + Vec3::new(10. * cos_f * cos_t, 10. * cos_f * sin_t, 10. * sin_f)
    })?;
    for (key, a, b, reason) in [
        ("spring-parallel", tp, tp, "run parallel"),
        ("spring-behind", -tp, tq, "cross behind"),
    ] {
        let error = spring_curve(&plane, p, a, q, b).err().ok_or("expected spring refusal")?;
        emit_refusal(key, error.reason, reason)?;
    }
    let cylinder = Face { kind: FaceKind::Cylinder, radius: 5., axis, ..Face::default() };
    let tp = Vec3::new(0.6, 0.8, 1.).unitize()?;
    let tq = Vec3::new(0.6, -0.8, 1.).unitize()?;
    let p = Point3::new(4., -3., 0.);
    let error = spring_curve(&cylinder, p, tp, Point3::new(4., 3., 100.), tq)
        .err().ok_or("expected a nonpositive spring weight")?;
    emit_refusal("spring-weight", error.reason, "weight would not stay positive")?;
    if spring_curve(&cylinder, p, tp, Point3::new(-4., 3., 1.), tq).is_ok() {
        return Err("accepted antipodal rail ends".into());
    }
    println!("spring-antipodal\t0");
    Ok(())
}

fn emit_authored(name: &str, face: Face, site: impl Fn(f64) -> Point3) -> Result<(), Box<dyn Error>> {
    let tangent = |s| (site(s + 1e-6) - site(s - 1e-6)).unitize();
    emit(name, face, site(0.), tangent(0.)?, site(1.), tangent(1.)?)
}

fn emit(name: &str, face: Face, p: Point3, tp: Vec3, q: Point3, tq: Vec3) -> Result<(), Box<dyn Error>> {
    print!("spring-{name}-contact");
    for vector in [p, tp, q, tq] {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", vector.x, vector.y, vector.z);
    }
    println!();
    let spring = spring_curve(&face, p, tp, q, tq).map_err(|error| format!("{name}: {error:?}"))?;
    emit_nets(name, &spring);
    Ok(())
}

pub(super) fn emit_nets(name: &str, curve: &SpringCurve) {
    for (rail, half) in [("p", &curve.from_p), ("q", &curve.from_q)] {
        for (kind, controls) in [("curve", &half.curve), ("u", &half.partials[0]), ("v", &half.partials[1])] {
            print!("spring-{name}-{rail}-{kind}");
            for control in controls {
                for value in control {
                    print!("\t{value:.17e}");
                }
            }
            println!();
        }
    }
}
