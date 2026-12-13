use solidcore::{
    Kernel,
    geom::extent2d::Extent2d,
    math::Point2,
    nurbs::b_spline_surface::SurfParamType,
    surface::{extend::Continuity, side::BoxSide, surface::{Surface, SurfaceKind}},
    topology::brep::sheet::sheet_on,
};
use solidcore_convert::brep::{to_kernel_body, to_record};
use std::error::Error;

#[allow(dead_code)]
#[path = "high_order_rounds.rs"]
mod high_order_rounds;

fn main() {
    run();
}

pub(crate) fn run() {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| cases().unwrap()).unwrap().join().unwrap();
}

fn cases() -> Result<(), Box<dyn Error>> {
    high_order_rounds::replay_spline_chamfer("polynomial", polynomial)?;
    high_order_rounds::replay_spline_chamfer("curved-leader", |_, surface| face("curved-leader", surface))?;
    Ok(())
}

fn polynomial(k: &Kernel, surface: Surface) -> Result<(), Box<dyn Error>> {
    face("polynomial", surface.clone())?;
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let side = BoxSide::VMax;
    let extended = surface.extended_by_distance(k, &domain, side, Continuity::Natural, 0.045)?
        .ok_or("missing section extension")?;
    continuation(k, "across", &extended.surface, side, &domain)?;
    let SurfaceKind::ProceduralBlend(blend) = surface.kind() else { return Err("missing the chamfer definition".into()) };
    let clipped = Surface::from(blend.split_at(k, 0.6, SurfParamType::U)?.0);
    let domain = clipped.natural_uv_domain_with_nurb(k)?;
    let side = BoxSide::UMax;
    let extended = clipped.extended_by_distance(k, &domain, side, Continuity::Natural, 0.055)?
        .ok_or("missing spine extension")?;
    continuation(k, "along", &extended.surface, side, &domain)?;
    Ok(())
}

fn face(name: &str, surface: Surface) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let (mut sheet, _) = sheet_on(&mut k, surface, 1e-7)?;
    let (record, _) = to_record(&mut k, &mut sheet)?;
    let rebuilt = to_kernel_body(&mut k, &record, false)?;
    let face = rebuilt.face(rebuilt.face_list()[0])?.surface.as_ref().ok_or("missing rebuilt face")?;
    print!("{name}");
    for (u, v) in [(0.17, 0.), (0.31, 0.75), (0.53, 0.5), (0.57, 0.34), (0.67, 1.), (0.82, 0.3)] {
        jet(&k, face, Point2::new(u, v))?;
    }
    println!();
    Ok(())
}

fn continuation(k: &Kernel, name: &str, surface: &Surface, side: BoxSide, original: &Extent2d) -> Result<(), Box<dyn Error>> {
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    print!("{name}\t{:.17e}", side.at(&domain));
    let a = side.point(original, 0.5);
    let b = side.point(&domain, 0.5);
    for t in [0., 0.31, 0.64] {
        jet(k, surface, a + (b - a) * t)?;
    }
    println!();
    Ok(())
}

fn jet(k: &Kernel, surface: &Surface, uv: Point2) -> Result<(), Box<dyn Error>> {
    let SurfaceKind::ProceduralBlend(blend) = surface.kind() else { return Err("expected a certified chamfer".into()) };
    let t = blend.definition_parameters(uv);
    let jet = blend.evaluate_definition(k, t.x, t.y, 1, 1)?;
    print!("\t{:.17e}\t{:.17e}", uv.x, uv.y);
    for value in [jet[0][0], jet[1][0], jet[0][1]] {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", value.x, value.y, value.z);
    }
    Ok(())
}
