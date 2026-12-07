// Replays the four blends from SolidCore's fork_856b54e_tangent_end regression.
use solidcore::{
    Brep, Kernel,
    blend::fillet_executive::api::fillet_edges,
    boolean::api_brep::boolean_union,
    curve::curve::Curve,
    mass::integrator::properties::{brep_area, brep_volume_default},
    math::{Point3, Vec3},
    primitive::api_curves as curves,
    sweep::api_brep::create_linear_sweep,
    topology::{EdgeId, edge, brep::validation::{CheckLevel, check_brep}},
};
use solidcore_convert::brep::to_record;
use solidcore_step::write::{GeomWriter, Writer, topology};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    measure(1)
}

pub fn run_chamfers() -> Result<(), Box<dyn Error>> {
    measure(0)
}

fn measure(section: u32) -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(move || measure_front(section).and_then(|_| measure_concave(section)).map_err(|err| err.to_string()))?
        .join().map_err(|_| "tangent-end blend probe panicked")??;
    Ok(())
}

pub(super) fn peg() -> Result<(Kernel, Brep), Box<dyn Error>> {
    let mut k = Kernel::default();
    k.fixes.fillet_trace_reaches_rails = true;
    k.fixes.fillet_chamfer_cone_on_arc = true;
    let p = Point3::new;
    let line = |a, b| curves::create_line_segment(a, b).map(Curve::from);
    let direction = Vec3::new(0., 0., 1.);
    let bar = [
        line(p(0., 0., 0.), p(40., 0., 0.))?,
        Curve::from(curves::create_arc(p(40., 8., 0.), 8., -90., 90.)?),
        line(p(40., 16., 0.), p(0., 16., 0.))?,
        line(p(0., 16., 0.), p(0., 0., 0.))?,
    ];
    let bar = create_linear_sweep(&mut k, &bar.each_ref().map(Some), direction, 10., true)?;
    let disc = Curve::from(curves::create_circle(p(40., 8., 10.), 8.)?);
    let disc = create_linear_sweep(&mut k, &[Some(&disc)], direction, 10., true)?;
    let body = boolean_union(&mut k, bar, disc)?;
    Ok((k, body))
}

fn measure_front(section: u32) -> Result<(), Box<dyn Error>> {
    let (mut k, mut body) = peg()?;
    if let Some(path) = std::env::var_os("TEDTOOLKIT_TANGENT_END_SOURCE_STEP_OUTPUT") {
        let (record, _) = to_record(&mut k, &mut body)?;
        let mut writer = Writer::new();
        topology::brep(&mut GeomWriter::new(&mut writer), &record, "tangent-end source")?;
        std::fs::write(path, writer.file("tangent-end-source.stp", "AUTOMOTIVE_DESIGN"))?;
    }
    let p = Point3::new;
    blend("front", section, &mut k, &mut body, p(0., 0., 10.), p(40., 0., 10.))?;
    rib("front-rib", &k, &body, p(40., 0., 8.), p(40. - 28f64.sqrt(), 2., 10.))
}

fn measure_concave(section: u32) -> Result<(), Box<dyn Error>> {
    let (mut k, mut body) = peg()?;
    let p = Point3::new;
    blend("concave", section, &mut k, &mut body, p(40., 0., 10.), p(40., 16., 10.))?;
    rib("concave-front-rib", &k, &body, p(40., 0., 12.), p(34., 0., 10.))?;
    rib("concave-back-rib", &k, &body, p(40., 16., 12.), p(34., 16., 10.))
}

fn blend(key: &str, section: u32, k: &mut Kernel, body: &mut Brep, start: Point3, end: Point3) -> Result<(), Box<dyn Error>> {
    let faces = body.face_list().len();
    let area = brep_area(k, body, 1e-10)?;
    let volume = brep_volume_default(k, body, 1e-9)?;
    let (source, _) = find_edge(body, start, end)?;
    fillet_edges(k, body, &[source], 2., section, 1, 1.)?;
    if !check_brep(k, body, CheckLevel::Level2)?.lines().is_empty() {
        return Err("invalid tangent-end blend".into());
    }
    let area_change = brep_area(k, body, 1e-10)? - area;
    let volume_change = brep_volume_default(k, body, 1e-9)? - volume;
    println!("{key}-measures\t{}\t{area_change:.17e}\t{volume_change:.17e}", body.face_list().len() - faces);
    Ok(())
}

pub(super) fn rib(key: &str, k: &Kernel, body: &Brep, start: Point3, end: Point3) -> Result<(), Box<dyn Error>> {
    let (rib, reversed) = find_edge(body, start, end)?;
    let curve = edge::curve(body, rib)?.ok_or("missing tangent rib geometry")?;
    let domain = edge::interval(body, rib)?;
    print!("{key}");
    for i in 0..=16 {
        let fraction = f64::from(if reversed { 16 - i } else { i }) / 16.;
        let point = curve.evaluate_point(k, domain.evaluate(fraction))?;
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
    }
    println!();
    Ok(())
}

pub(super) fn find_edge(body: &Brep, first: Point3, last: Point3) -> Result<(EdgeId, bool), Box<dyn Error>> {
    let mut found = None;
    for &id in body.edge_list() {
        let (Some(start), Some(end)) = edge::start_end_vertices(body, id)? else {
            continue;
        };
        let a = body.vertex(start)?.point;
        let b = body.vertex(end)?.point;
        let near = |x: Point3, y: Point3| (x - y).length() < 1e-6;
        let forward = near(a, first) && near(b, last);
        let reversed = near(b, first) && near(a, last);
        if (forward || reversed) && found.replace((id, reversed)).is_some() {
            return Err("multiple edges match the endpoint pair".into());
        }
    }
    found.ok_or_else(|| format!("missing edge from {first:?} to {last:?}").into())
}
