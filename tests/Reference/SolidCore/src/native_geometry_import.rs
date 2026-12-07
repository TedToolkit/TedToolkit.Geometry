//! Captures native v4 geometry and the checks before it is turned into a kernel body.

use solidcore::{Kernel, Vec3, primitive::api_primitives::{create_cone, create_cylinder, create_sphere, create_torus}};
use solidcore::{math::Point2, surface::surface::Surface as KernelSurface, topology::brep::sheet::sheet_on};
use solidcore_convert::brep::to_record;
use solidcore_ops::{Body, blend::{Blend, Corners, blend}, make_cylinder, session};
use solidcore_record::brep::{Brep, Curve, Edge, Frame, Region, Shell, Surface, VERSION, Vertex};
use serde_json::{Value, json};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    for (name, mut body) in [
        ("sphere", create_sphere(&mut k, Vec3::ZERO, 2.)?),
        ("cone", create_cone(&mut k, Vec3::ZERO, 3., 1.5, 4.)?),
        ("torus", create_torus(&mut k, Vec3::ZERO, 4., 1.)?),
    ] {
        let record = to_record(&mut k, &mut body)?.0;
        record.validate()?;
        let (kernel, _) = Body::from_record(&record, true)?;
        println!("{name}\t{}\t{}\t{}\t{:.17e}", record.faces.len(), record.edges.len(),
            record.vertices.len(), kernel.volume(1e-6)?);
        emit(&format!("{name}-body"), &serde_json::to_value(&record)?);
    }

    let center = Vec3::new(7., -2., 1.);
    let mut cylinder = create_cylinder(&mut k, center, 2., 3.)?;
    let cylinder = to_record(&mut k, &mut cylinder)?.0;
    let mut placed = cylinder.clone();
    let (face, wall) = placed.faces.iter_mut().enumerate().find(|(_, face)| face.nurbs.is_some())
        .expect("cylinder wall with a form");
    wall.surface = Surface::PlacedRevolution {
        profile: Box::new(Curve::Line { start: [2., 0., 0.], end: [2., 0., 1.] }),
        origin: [0.; 3],
        axis: [0., 0., 1.],
        matrix: [[0., 1., 0., 0.], [-1., 0., 0., 0.], [0., 0., 3., 0.], [7., -2., 1., 1.]],
        forward: false,
    };
    placed.validate()?;
    let (kernel, _) = Body::from_record(&placed, true)?;
    let chart = solidcore_convert::surface(&placed.faces[face].surface)?;
    let at = solidcore::eval::SurfaceEval::new(&chart)?.point([0., 0.25]).ok_or("placed label point")?;
    println!("placed\t{face}\t{}\t{}\t{}\t{:.17e}", at.x, at.y, at.z, kernel.volume(1e-6)?);
    emit("placed-body", &serde_json::to_value(&placed)?);

    let w = std::f64::consts::FRAC_1_SQRT_2;
    let ellipse = wire(
        Curve::Ellipse { frame: Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] }, radii: [3., 2.] },
        Some(Curve::RationalSpline { knots: vec![0., 0., 0., 1., 1., 1.],
            homogeneous: vec![[3., 0., 0., 1.], [3. * w, 2. * w, 0., w], [0., 2., 0., 1.]] }),
        [[3., 0., 0.], [0., 2., 0.]],
    );
    ellipse.validate()?;
    let curve = solidcore_convert::curve(ellipse.edges[0].parameters())?;
    let at = solidcore::eval::CurveEval::new(&curve)?.point(0.5).ok_or("ellipse point")?;
    println!("ellipse\t{}\t{}\t{}", at.x, at.y, at.z);
    emit("ellipse-body", &serde_json::to_value(&ellipse)?);

    let intersection = wire(Curve::SurfaceIntersection {
        surfaces: [
            Box::new(Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] }),
            Box::new(Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 0., 1.] }),
        ],
        leader: Box::new(Curve::Polyline { points: vec![[0.; 3], [1., 0., 0.]] }),
        tolerance: 1e-7,
    }, None, [[0.; 3], [1., 0., 0.]]);
    intersection.validate()?;
    let curve = solidcore_convert::curve(intersection.edges[0].parameters())?;
    let at = solidcore::eval::CurveEval::new(&curve)?.point(0.5).ok_or("intersection point")?;
    println!("intersection\t{}\t{}\t{}", at.x, at.y, at.z);
    emit("intersection-body", &serde_json::to_value(&intersection)?);
    let exact_trace = wire(Curve::SurfaceIntersection {
        surfaces: [
            Box::new(Surface::Sphere { frame: Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] }, radius: 2. }),
            Box::new(Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] }),
        ],
        leader: Box::new(Curve::Polyline { points: vec![[2., 0., 0.], [0., 2., 0.]] }),
        tolerance: 0.,
    }, None, [[2., 0., 0.], [0., 2., 0.]]);
    exact_trace.validate()?;
    let curve = solidcore_convert::curve(exact_trace.edges[0].parameters())?;
    let at = solidcore::eval::CurveEval::new(&curve)?.point(0.5).ok_or("zero-tolerance intersection point")?;
    println!("intersection-zero\t{}\t{}\t{}", at.x, at.y, at.z);
    emit("intersection-zero-body", &serde_json::to_value(&exact_trace)?);

    let raw = serde_json::to_value(&cylinder)?;
    let rational = cylinder.faces.iter().position(|f| matches!(f.nurbs, Some(Surface::RationalSpline { .. }))).expect("rational wall");
    let mut weight = raw.clone();
    weight["faces"][rational]["nurbs"]["homogeneous"][0][0][3] = json!(0.);
    let mut radial = raw.clone();
    let upper = radial["edges"][0]["uses"][0]["upper"].as_bool().unwrap();
    radial["edges"][0]["uses"][0]["upper"] = json!(!upper);
    let mut vertex = raw.clone();
    vertex["edges"][0]["vertices"][0] = json!(99);
    let mut pcurve = raw.clone();
    let twists = pcurve["faces"][0]["loops"][0]["edges"][0]["pcurve"]["knots"].as_array_mut().unwrap();
    for knot in twists {
        *knot = json!(knot.as_f64().unwrap() + 20.);
    }
    let mut schema = raw.clone();
    schema["vertices"][0]["unknown"] = json!(null);
    let mut order = serde_json::to_value(&ellipse)?;
    order["edges"][0]["vertices"] = json!([1, 0]);
    let mut decisions = Vec::new();
    for (name, value) in [("radial", radial), ("vertex", vertex), ("weight", weight), ("pcurve", pcurve),
                           ("schema", schema), ("order", order)] {
        let refuses = serde_json::from_value::<Brep>(value.clone()).map(|record| record.validate().is_err()).unwrap_or(true);
        decisions.push(u8::from(refuses));
        emit(&format!("{name}-bad"), &value);
    }
    print!("invalid-geometry");
    for decision in decisions {
        print!("\t{decision}");
    }
    println!();
    rounded_rim()?;
    super::high_order_rounds::replay_spline_chamfer("rational", |_, blend| blend_sheet("procedural-chamfer", blend))?;
    super::high_order_rounds::replay_varying_equal_area_round(|_, blend| blend_sheet("procedural-equal-area", blend))?;
    super::high_order_rounds::replay_variable_radius_round(|_, blend| blend_sheet("procedural-radius-law", blend))?;
    Ok(())
}

fn blend_sheet(name: &str, surface: KernelSurface) -> Result<(), Box<dyn std::error::Error>> {
    use solidcore_record::brep::blend::BlendDefinition;
    let mut k = Kernel::default();
    let (mut sheet, _) = sheet_on(&mut k, surface, 1e-7)?;
    let (record, _) = to_record(&mut k, &mut sheet)?;
    let rebuilt = solidcore_convert::brep::to_kernel_body(&mut k, &record, false)?;
    let face = rebuilt.face(rebuilt.face_list()[0])?.surface.as_ref().ok_or("missing procedural face")?;
    print!("{name}");
    for (u, v) in [(0.19, 0.31), (0.48, 0.56), (0.77, 0.85)] {
        let jet = face.evaluate_simple(&k, Point2::new(u, v), 1, 1, Default::default())?;
        print!("\t{u:.17e}\t{v:.17e}");
        for p in [jet[0][0], jet[1][0], jet[0][1]] {
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
        }
    }
    println!();
    emit(&format!("{name}-body"), &serde_json::to_value(&record)?);

    if name == "procedural-chamfer" {
        let mut bad = record;
        let Surface::Blend { definition } = &mut bad.faces[0].surface else {
            return Err("missing native procedural definition".into());
        };
        let BlendDefinition::Procedural(def) = &mut **definition else {
            return Err("missing native procedural definition".into());
        };
        def.map.a[1] = 0.1;
        def.map.b[1] = 0.8;
        let refused = solidcore_convert::brep::to_kernel_body(&mut k, &bad, false).is_err();
        println!("procedural-chamfer-refused\t{}", u8::from(refused));
        emit("procedural-chamfer-bad", &serde_json::to_value(&bad)?);
    }
    Ok(())
}

fn rounded_rim() -> Result<(), Box<dyn std::error::Error>> {
    session::set_thread_fixes(solidcore::kernel::UpstreamFixes::NAMES.iter().copied())?;
    for edge in 0..3 {
        let puck = make_cylinder([0.; 3], 10., 8.)?;
        if blend(&puck, Blend::Round, &[edge], &[2.5], &[], Corners::Filled).is_err() {
            continue;
        }
        let record = puck.to_record()?.0;
        let face = record.faces.iter().position(|f| matches!(f.surface, Surface::Blend { .. })).ok_or("missing rim blend")?;
        let (body, _) = Body::from_record(&record, true)?;
        println!("rim-round\t{face}\t{:.17e}", body.volume(1e-8)?);
        emit("rim-round-body", &serde_json::to_value(&record)?);

        let mut bent = record;
        let Some(Surface::RationalSpline { homogeneous, .. }) = &mut bent.faces[face].nurbs else {
            return Err("missing rational blend form".into());
        };
        homogeneous[2][1][0] += 0.3;
        println!("rim-round-refused\t{}", u8::from(Body::from_record(&bent, true).is_err()));
        emit("rim-round-bad", &serde_json::to_value(&bent)?);
        return Ok(());
    }
    Err("missing rounded cylinder".into())
}

fn wire(curve: Curve, nurbs: Option<Curve>, points: [[f64; 3]; 2]) -> Brep {
    Brep {
        version: VERSION, tolerance: 1e-7,
        regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Wire { edges: vec![0] }],
        faces: vec![],
        edges: vec![Edge { curve, nurbs, interval: [0., 1.], vertices: [0, 1], tolerance: 1e-7, uses: vec![] }],
        vertices: points.map(|point| Vertex { point, tolerance: 1e-7 }).to_vec(),
    }
}

fn emit(name: &str, record: &Value) {
    println!("{name}\t{record}");
}
