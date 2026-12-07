// Replays the single drafted front round in SolidCore's fork_9bebf34_tangent_end_cases.
use crate::tangent_end_round::{find_edge, rib};
use solidcore::{
    Brep, Kernel,
    blend::{fillet_executive::session::FilletSession, fillet_solver::p1::FilletSurfaceGeneratorType},
    boolean::api_brep::boolean_union,
    curve::curve::Curve,
    kernel::UpstreamFixes,
    mass::integrator::properties::{brep_area, brep_volume_default},
    math::Point3,
    primitive::api_curves as curves,
    sweep::api_brep::{OffsetCornerType, TaperExtrude, create_taper_extrude_with_corner},
    topology::brep::{
        p5::{StitchAndOrientOptions, stitch_and_orient},
        validation::{CheckLevel, check_brep},
    },
};
use solidcore_convert::brep::to_record;
use solidcore_step::write::{GeomWriter, Writer, topology};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| measure().map_err(|err| err.to_string()))?
        .join().map_err(|_| "drafted tangent probe panicked")??;
    Ok(())
}

fn draft(k: &mut Kernel, profile: &[Curve]) -> Result<Brep, Box<dyn Error>> {
    let refs: Vec<_> = profile.iter().map(Some).collect();
    match create_taper_extrude_with_corner(k, &refs, 10., 5., 3, OffsetCornerType::LinearExtension)? {
        TaperExtrude::Solid(body) => Ok(body),
        TaperExtrude::Refused(_) => Err("drafted tangent fixture refused".into()),
    }
}

fn measure() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    for &name in UpstreamFixes::NAMES {
        *k.fixes.flag_mut(name).ok_or("missing SolidCore fix")? = true;
    }
    let p = Point3::new;
    let line = |a, b| curves::create_line_segment(a, b).map(Curve::from);
    let rise = 5f64.to_radians();
    let offset = 10. * rise.tan();
    let bar = draft(&mut k, &[
        line(p(0., 0., 0.), p(40., 0., 0.))?,
        Curve::from(curves::create_arc(p(40., 8., 0.), 8., -90., 90.)?),
        line(p(40., 16., 0.), p(0., 16., 0.))?,
        line(p(0., 16., 0.), p(0., 0., 0.))?,
    ])?;
    let disc = draft(&mut k, &[Curve::from(curves::create_circle(p(40., 8., 10.), 8. - offset)?)])?;
    let mut body = boolean_union(&mut k, bar, disc)?;
    let faces = body.face_list().len();
    let area = brep_area(&k, &mut body, 1e-9)?;
    let volume = brep_volume_default(&k, &mut body, 1e-7)?;
    if let Some(path) = std::env::var_os("TEDTOOLKIT_DRAFTED_TANGENT_STEP_OUTPUT") {
        let (record, _) = to_record(&mut k, &mut body)?;
        let mut writer = Writer::new();
        topology::brep(&mut GeomWriter::new(&mut writer), &record, "drafted tangent source")?;
        std::fs::write(path, writer.file("drafted-tangent-source.stp", "AUTOMOTIVE_DESIGN"))?;
    }
    let (source, _) = find_edge(&body, p(offset, offset, 10.), p(40., offset, 10.))?;
    {
        let mut session = FilletSession::new(&mut k, &mut body)?;
        session.prepare_per_edge_constant_radius(&mut k, &[source], &[2.], &[FilletSurfaceGeneratorType::Circular], 1, 1.)?;
        session.do_fillet(&mut k)?;
    }
    stitch_and_orient(&mut k, &mut body, &StitchAndOrientOptions::default())?;
    if !check_brep(&mut k, &mut body, CheckLevel::Level2)?.lines().is_empty() {
        return Err("invalid drafted tangent round".into());
    }
    let area_change = brep_area(&k, &mut body, 1e-9)? - area;
    let volume_change = brep_volume_default(&k, &mut body, 1e-7)? - volume;
    println!("drafted-measures\t{}\t{area_change:.17e}\t{volume_change:.17e}", body.face_list().len() - faces);
    let center_y = 8. * rise.tan() + 2. / rise.cos();
    let inset = center_y - offset;
    let reach = (inset * (2. * (8. - offset) - inset)).sqrt();
    rib("drafted-rib", &k, &body, p(40., center_y - 2. * rise.cos(), 8. + 2. * rise.sin()),
        p(40. - reach, center_y, 10.))
}
