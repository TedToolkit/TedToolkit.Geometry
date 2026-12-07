// Replays the pinned WR-300 adjacent, four-edge, and inclined-side rounds.
use solidcore::{
    Brep, Kernel, blend::{fillet_executive::{api::variable_radius_fillet, session::FilletSession},
        fillet_standard_solver::p1::{FilletLaw, FilletLawKind}}, boolean::api_brep::boolean_intersection,
    mass::integrator::properties::{brep_area, brep_volume_default},
    eval::Frame, math::{Point2, Point3, Vec3}, primitive::api_primitives::create_box,
    nurbs::b_spline_curve::p1::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
    prism::{extrude::extrude_region, profile::{Loop2, Region2, Seg2}},
    topology::{EdgeId, edge, brep::{p2::is_manifold_solid, p5::{stitch_and_orient, StitchAndOrientOptions}, validation::{CheckLevel, check_brep}},
        proto_topology::p1::api_transform::{api_rotate, TransformObject}},
};
use solidcore_record::brep::Brep as BrepRecord;
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    for (name, count) in [("wr300-two", 2), ("wr300-four", 4)] {
        let mut kernel = Kernel::default();
        kernel.fixes.fillet_variable_span_follows_fillet = true;
        let mut body = create_box(&mut kernel, Point3::ZERO, 10., 10., 10.)?;
        let points = [
            Point3::new(10., 5., 10.), Point3::new(5., 10., 10.),
            Point3::new(0., 5., 10.), Point3::new(5., 0., 10.),
        ];
        let edges = points[..count].iter()
            .map(|&point| super::ball_corners::pick(&kernel, &body, point))
            .collect::<Result<Vec<_>, _>>()?;
        variable_radius_fillet(&mut kernel, &mut body, &edges, 0.5, 2., 1, 1)?;
        write_round(name, &mut kernel, &mut body)?;
    }
    slanted("slanted", 15., 15.)?;
    slanted("slanted-asymmetric", 12., 19.)?;
    skewed("skew-two", 2)?;
    skewed("skew-four", 4)?;
    polygon("triangle", &[(0., 0.), (10., 0.), (0., 10.)], 0.4, 1.3)?;
    polygon("pentagon", &[(0., 0.), (12., 0.), (12., 9.), (9., 12.), (0., 12.)], 0.4, 1.3)?;
    zero_radius_ends()?;
    // The debug integrator subdivides deeply for the small-radius exit.
    std::thread::Builder::new().stack_size(64 * 1024 * 1024)
        .spawn(|| rounded_end_cases().map_err(|error| error.to_string()))?
        .join().map_err(|_| "Rounded-end reference panicked")?.map_err(Into::into)
}

// Replays linear_radius_to_zero_closes_a_box_round_to_the_corner.
fn zero_radius_ends() -> Result<(), Box<dyn Error>> {
    for (name, zero_at_start, fixes) in [("zero-forward", false, false), ("zero-reverse", true, false),
                                        ("zero-all-forward", false, true), ("zero-all-reverse", true, true)] {
        let mut k = Kernel::default();
        if fixes {
            k.fixes = solidcore::kernel::UpstreamFixes::all();
        }
        let mut body = create_box(&mut k, Point3::ZERO, 10., 20., 30.)?;
        let selected = super::ball_corners::pick(&k, &body, Point3::new(10., 10., 30.))?;
        let interval = edge::interval(&body, selected)?;
        let curve = edge::curve(&body, selected)?.ok_or("Missing taper source curve")?;
        let forward = curve.evaluate_point(&k, interval.min())?.y < 10.;
        let (first, last) = if forward == zero_at_start { (0., 4.) } else { (4., 0.) };
        let law_curve = BSplineCurve::create_canonical(&CanonicalData {
            dim: 3, degree: 1, control_points: &[Point3::new(first, 0., 0.), Point3::new(last, 1., 0.)],
            form: BSplineCurveForm::default(), knot_multiplicities: &[2, 2], knots: &[0., 1.],
            knot_type: KnotType::default(), weights: None, trim: None,
        })?;
        {
            let law = FilletLaw::new(FilletLawKind::BSpline { law_curve, extended_law: None });
            let mut session = FilletSession::new(&mut k, &mut body)?;
            session.prepare_variable_radius_edges(&mut k, &[selected], 4., law, 1, 1)?;
            session.create_corners(&mut k, None)?;
            session.do_filleting(&mut k, None)?;
        }
        stitch_and_orient(&mut k, &mut body, &StitchAndOrientOptions::default())?;
        write_measured_round(name, &mut k, &mut body, 1400.0_f64.sqrt())?;
    }
    Ok(())
}

fn skewed(name: &str, count: usize) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    k.fixes.fillet_variable_span_follows_fillet = true;
    let cube = create_box(&mut k, Point3::ZERO, 10., 10., 10.)?;
    let mut cutter = create_box(&mut k, Point3::new(-100., -100., -100.), 110., 200., 200.)?;
    api_rotate(&mut k, Some(TransformObject::Brep(&mut cutter)),
        Point3::new(10., 10., 0.), Vec3::new(0., 0., 1.), -15.)?;
    let mut body = boolean_intersection(&mut k, cube, cutter)?;
    let shear = 15.0_f64.to_radians().tan();
    let picks = [Point3::new(10. - 5. * shear, 5., 10.), Point3::new(5., 10., 10.),
        Point3::new(0., 5., 10.), Point3::new(5. * (1. - shear), 0., 10.)];
    let selected = picks[..count].iter().map(|&p| super::ball_corners::pick(&k, &body, p)).collect::<Result<Vec<_>, _>>()?;
    polygon_round(name, &mut k, &mut body, &selected, 0.5, 2., 10. * 3.0_f64.sqrt())
}

fn polygon(name: &str, points: &[(f64, f64)], first: f64, last: f64) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    k.fixes.fillet_variable_span_follows_fillet = true;
    let plane = Frame { origin: [0., 0., 0.], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    let pairs = points.iter().zip(points.iter().cycle().skip(1));
    let segs = pairs.clone().map(|(&(ax, ay), &(bx, by))| Seg2::Line { a: Point2::new(ax, ay), b: Point2::new(bx, by) }).collect();
    let profile = Region2 { outer: Loop2 { segs }, holes: vec![] };
    let mut body = extrude_region(&mut k, &plane, &profile, 0., 10.)?;
    let selected = pairs.map(|(&(ax, ay), &(bx, by))| {
        super::ball_corners::pick(&k, &body, Point3::new((ax + bx) / 2., (ay + by) / 2., 10.))
    }).collect::<Result<Vec<_>, _>>()?;
    polygon_round(name, &mut k, &mut body, &selected, first, last, 30.)
}

fn polygon_round(name: &str, kernel: &mut Kernel, body: &mut Brep, selected: &[EdgeId], first: f64, last: f64,
    diagonal: f64) -> Result<(), Box<dyn Error>> {
    write_measured_round(&format!("{name}-source"), kernel, body, diagonal)?;
    print!("{name}-orientations");
    for &id in selected {
        let interval = edge::interval(body, id)?;
        let curve = edge::curve(body, id)?.ok_or("Missing selected polygon edge")?;
        for at in [interval.min(), interval.max()] {
            let p = curve.evaluate_point(kernel, at)?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
        }
    }
    println!();
    variable_radius_fillet(kernel, body, selected, first, last, 1, 1)?;
    write_measured_round(name, kernel, body, diagonal)
}

fn slanted(name: &str, x_angle: f64, y_angle: f64) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    k.fixes.fillet_variable_span_follows_fillet = true;
    let cube = create_box(&mut k, Point3::ZERO, 10., 10., 10.)?;
    let mut x_side = create_box(&mut k, Point3::new(-100., -100., -100.), 110., 200., 200.)?;
    api_rotate(&mut k, Some(TransformObject::Brep(&mut x_side)),
        Point3::new(10., 0., 10.), Vec3::new(0., 1., 0.), x_angle)?;
    let mut y_side = create_box(&mut k, Point3::new(-100., -100., -100.), 200., 110., 200.)?;
    api_rotate(&mut k, Some(TransformObject::Brep(&mut y_side)),
        Point3::new(0., 10., 10.), Vec3::new(1., 0., 0.), -y_angle)?;
    let half = boolean_intersection(&mut k, cube, x_side)?;
    let mut body = boolean_intersection(&mut k, half, y_side)?;
    super::rounded_boxes::write_observations(&format!("{name}-source"), &mut k, &mut body, 10. * 3.0_f64.sqrt())?;
    let selected = [
        super::ball_corners::pick(&k, &body, Point3::new(10., 5., 10.))?,
        super::ball_corners::pick(&k, &body, Point3::new(5., 10., 10.))?,
    ];
    variable_radius_fillet(&mut k, &mut body, &selected, 0.5, 2., 1, 1)?;
    write_round(name, &mut k, &mut body)
}

fn write_round(name: &str, kernel: &mut Kernel, body: &mut Brep) -> Result<(), Box<dyn Error>> {
    let record = checked_record(name, kernel, body)?;
    write_vertices(name, &record);
    super::rounded_boxes::write_observations(name, kernel, body, 10. * 3.0_f64.sqrt())
}

fn rounded_end_cases() -> Result<(), Box<dyn Error>> {
    let diagonal = 60.0_f64.hypot(40.).hypot(20.);
    for (name, r0, r1, turned) in [("retry-forward", 1., 5., false), ("retry-larger-start", 2., 5., false),
        ("retry-turned", 5., 1., true), ("retry-small", 5., 1., false), ("retry-small-2", 5., 2., false)] {
        let mut k = Kernel::default();
        let mut body = create_box(&mut k, Point3::ZERO, 60., 40., 20.)?;
        if turned {
            api_rotate(&mut k, Some(TransformObject::Brep(&mut body)),
                Point3::new(30., 20., 0.), Vec3::new(0., 0., 1.), 180.)?;
        }
        let corner = super::ball_corners::pick(&k, &body, Point3::new(60., 40., 10.))?;
        {
            let mut session = FilletSession::new(&mut k, &mut body)?;
            session.prepare_constant_radius_edges(&mut k, &[corner], 5., 1, 1, 1.)?;
            session.do_fillet(&mut k)?;
        }
        let options = StitchAndOrientOptions::default();
        stitch_and_orient(&mut k, &mut body, &options)?;
        if name == "retry-forward" {
            write_measured_round("retry-source", &mut k, &mut body, diagonal)?;
        }
        let top = super::ball_corners::pick(&k, &body, Point3::new(25., 40., 20.))?;
        {
            let mut session = FilletSession::new(&mut k, &mut body)?;
            session.prepare_variable_radius_edges(&mut k, &[top], r0, FilletLaw::linear(r0, r1, None), 1, 1)?;
            session.do_fillet(&mut k)?;
        }
        stitch_and_orient(&mut k, &mut body, &options)?;
        write_measured_round(name, &mut k, &mut body, diagonal)?;
    }
    Ok(())
}

pub(super) fn write_measured_round(name: &str, kernel: &mut Kernel, body: &mut Brep, diagonal: f64) -> Result<(), Box<dyn Error>> {
    if !is_manifold_solid(body)? {
        return Err(format!("Native round case {name} is not a manifold solid").into());
    }
    let record = checked_record(name, kernel, body)?;
    let area = brep_area(kernel, body, 1e-7)?;
    let volume = brep_volume_default(kernel, body, 1e-8)?;
    println!("{name}\t{}\t{}\t{}\t{}\t{area:.17e}\t{volume:.17e}",
        record.vertices.len(), record.edges.len(), record.faces.len(), record.regions.len());
    write_vertices(name, &record);
    let (planned, stats) = solidcore_tess::plan(&record, &solidcore_tess::MeshTolerance::chord(0.01), diagonal)?;
    let (mesh, refused) = planned.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Unmeshed native round case {name}: {:?}, {refused:?}", stats.unmeshed).into());
    }
    super::measure_mesh(&format!("{name}-mesh"), &mesh);
    Ok(())
}

fn checked_record(name: &str, kernel: &mut Kernel, body: &mut Brep) -> Result<BrepRecord, Box<dyn Error>> {
    if !check_brep(kernel, body, CheckLevel::Level2)?.lines().is_empty() {
        return Err(format!("Invalid native junction case {name}").into());
    }
    let (record, _) = solidcore_convert::brep::to_record(kernel, body)?;
    Ok(record)
}

fn write_vertices(name: &str, record: &BrepRecord) {
    print!("{name}-vertices");
    for vertex in &record.vertices {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", vertex.point[0], vertex.point[1], vertex.point[2]);
    }
    println!();
}
