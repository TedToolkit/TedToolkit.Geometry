use solidcore::{
    Kernel, Vec3, eval::SurfaceEval, geom::axis2_placement::Axis2Placement, math::Point3,
    nurbs::{b_spline_curve::NurbCircleParam, b_spline_surface::BSplineSurface},
    primitive::api_primitives::create_sphere, surface::surface::Surface as KernelSurface,
    topology::brep::sheet::sheet_on,
};
use solidcore_convert::brep::{to_kernel_body, to_record};
use solidcore_record::brep::{Brep, Surface, blend::{
    BlendDefinition, ChamferRecord, ChamferSizeRecord, ClassInputsRecord, ExactClassRecord,
    ExactNetKindRecord, ExactRoundDefinition, LeaderMapRecord, NurbsSurfaceRecord, SupportKindRecord, SupportRecord,
}};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let x_plane = plane(Point3::ZERO, Vec3::Y, Vec3::Z)?;
    let y_plane = plane(Point3::ZERO, Vec3::Z, Vec3::X)?;
    let planes = [support(&x_plane, SupportKindRecord::Plane)?, support(&y_plane, SupportKindRecord::Plane)?];

    let fillet_axis = Axis2Placement::new(Point3::new(1., 1., 0.), -Vec3::X, -Vec3::Y);
    let fillet = BSplineSurface::create_cone_patch(&fillet_axis, 1., 1., 0., 90., 3., NurbCircleParam::Quadratic)?;
    let line = sheet(&mut k, fillet)?;
    observe(&mut k, "line", line, ExactRoundDefinition {
        class: ExactClassRecord::Line, supports: planes.clone(), radius: 1., order: 1, leader: None,
        inputs: inputs([1., 1.], [1., 1., 1.], false), chamfer: None,
        leader_map: map(), net_kind: ExactNetKindRecord::Cylinder,
    })?;

    let chord = plane(Point3::new(0., 2., 0.), Vec3::new(1., -2., 0.), 3. * Vec3::Z)?;
    let chord = sheet(&mut k, chord)?;
    observe(&mut k, "chord", chord, ExactRoundDefinition {
        class: ExactClassRecord::Chord, supports: planes, radius: 0., order: 0, leader: None,
        inputs: inputs([1., 2.], [1., 2., 1.], false),
        chamfer: Some(ChamferRecord { size: ChamferSizeRecord::Distances([2., 1.]), wedge: std::f64::consts::FRAC_PI_2 }),
        leader_map: map(), net_kind: ExactNetKindRecord::Plane,
    })?;

    let cylinder_axis = Axis2Placement::new(Point3::new(0., 0., -1.), Vec3::X, Vec3::Y);
    let cylinder = BSplineSurface::create_cone_patch(&cylinder_axis, 1., 1., 0., 360., 2., NurbCircleParam::Quadratic)?;
    let d = std::f64::consts::FRAC_1_SQRT_2;
    let floor = plane(Point3::new(-d, 0., -d), Vec3::Y, Vec3::new(-d, 0., d))?;
    let mut sphere = create_sphere(&mut k, Point3::ZERO, 1.)?;
    let point = to_record(&mut k, &mut sphere)?.0;
    observe(&mut k, "point", point, ExactRoundDefinition {
        class: ExactClassRecord::Point,
        supports: [support(&cylinder, SupportKindRecord::Cylinder)?, support(&floor, SupportKindRecord::Plane)?],
        radius: 1., order: 1, leader: None, inputs: inputs([-1., 1.], [0., 0., 0.], true),
        chamfer: None, leader_map: map(), net_kind: ExactNetKindRecord::Sphere,
    })?;
    Ok(())
}

fn observe(k: &mut Kernel, name: &str, mut record: Brep, definition: ExactRoundDefinition) -> Result<(), Box<dyn Error>> {
    let face = &mut record.faces[0];
    let form = face.nurbs.take().unwrap_or_else(|| face.surface.clone());
    face.nurbs = Some(form);
    face.surface = Surface::Blend { definition: Box::new(BlendDefinition::ExactRound(Box::new(definition))) };
    let body = to_kernel_body(k, &record, false).map_err(|e| format!("{name}: {e}"))?;
    let face = &record.faces[0];
    let chart = solidcore_convert::surface(face.nurbs.as_ref().unwrap())?;
    let sample = [0, 1].map(|axis| (face.domain[axis][0] + face.domain[axis][1]) * 0.5);
    let p = SurfaceEval::new(&chart)?.point(sample).ok_or("missing exact form sample")?;
    println!("{name}\t{}\t{}\t{}\t{}\t{}\t{}", body.face_list().len(), sample[0], sample[1], p.x, p.y, p.z);
    println!("{name}-body\t{}", serde_json::to_string(&record)?);

    let mut bad = record;
    match bad.faces[0].nurbs.as_mut().unwrap() {
        Surface::RationalSpline { homogeneous, .. } => homogeneous[0][0][0] += 0.125,
        Surface::Spline { points, .. } => points[0][0][0] += 0.125,
        _ => return Err("unexpected exact spline type".into()),
    }
    println!("{name}-refused\t{}", u8::from(to_kernel_body(k, &bad, false).is_err()));
    println!("{name}-bad\t{}", serde_json::to_string(&bad)?);
    Ok(())
}

fn inputs(offsets: [f64; 2], centre: [f64; 3], ball_on_collapsed: bool) -> ClassInputsRecord {
    ClassInputsRecord { uv: [[0.35, 0.42]; 2], offsets, centre, tol: 1e-8, ball_on_collapsed, radii_can_change: false }
}

fn map() -> LeaderMapRecord {
    LeaderMapRecord { a: 0., b: 1., along_v: false }
}

fn plane(o: Point3, u: Vec3, v: Vec3) -> Result<BSplineSurface, Box<dyn Error>> {
    Ok(BSplineSurface::create_bilinear_surface(o, o + u, o + v, o + u + v)?)
}

fn sheet(k: &mut Kernel, form: BSplineSurface) -> Result<Brep, Box<dyn Error>> {
    let (mut body, _) = sheet_on(k, KernelSurface::from(form), 1e-7)?;
    Ok(to_record(k, &mut body)?.0)
}

fn support(form: &BSplineSurface, kind: SupportKindRecord) -> Result<SupportRecord, Box<dyn Error>> {
    let net = form.gw_nurb().ok_or("missing support form")?;
    let mut controls = Vec::new();
    let mut weights = Vec::new();
    for point in net.rows().flatten() {
        controls.push([point.x, point.y, point.z]);
        weights.push(point.w);
    }
    Ok(SupportRecord::Nurbs { kind, form: NurbsSurfaceRecord {
        u_degree: net.p() as u32, v_degree: net.q() as u32, u_count: net.n() as u32 + 1, v_count: net.m() as u32 + 1,
        u_knots: net.u_knots().to_vec(), v_knots: net.v_knots().to_vec(), points: controls,
        weights: net.is_rational().then_some(weights),
    }})
}
