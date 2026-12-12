use solidcore::{
    Kernel,
    error::SolidError,
    eval::Frame,
    mass::integrator::properties::{brep_area, brep_volume_default},
    math::{Point2, Point3},
    primitive::api_primitives::create_cylindrical_box,
    prism::{
        extrude::extrude_region,
        profile::{Loop2, Region2, Seg2},
    },
};
use solidcore_convert::brep::to_record;
use solidcore_tess::{MeshTolerance, WeldedMesh, plan};
use std::{collections::BTreeMap, error::Error};

pub(super) fn run(report_refusal: impl FnOnce(&SolidError)) -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    let direct = create_cylindrical_box(&mut kernel, Point3::new(0.0, 0.0, 0.0), 4.0, 1.5, 3.5, 0.0, 360.0);
    println!("primitive\t{}", u8::from(direct.is_ok()));
    let mut body = match direct {
        Ok(body) => body,
        Err(error) => {
            report_refusal(&error);
            eprintln!("SolidCore cylindrical box: {error}");
            kernel = Kernel::default();
            let frame = Frame { origin: [0.0, 0.0, 0.0], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] };
            let circle = |radius, sweep| Loop2 { segs: vec![Seg2::Arc {
                center: Point2::new(0.0, 0.0), radius, start: 0.0, sweep,
            }] };
            let annulus = Region2 {
                outer: circle(3.5, std::f64::consts::TAU),
                holes: vec![circle(1.5, -std::f64::consts::TAU)],
            };
            extrude_region(&mut kernel, &frame, &annulus, 0.0, 4.0)
                .map_err(|error| format!("annulus extrusion: {error:?}"))?
        }
    };
    let area = brep_area(&kernel, &mut body, 1e-6).map_err(|error| format!("area: {error:?}"))?;
    let volume = brep_volume_default(&kernel, &mut body, 1e-6).map_err(|error| format!("volume: {error:?}"))?;
    let (record, _) = to_record(&mut kernel, &mut body).map_err(|error| format!("record: {error:?}"))?;
    println!("body\t{}\t{}\t{}\t{}\t{area:.17}\t{volume:.17}",
        record.vertices.len(), record.edges.len(), record.faces.len(), record.regions.len());
    let (planned, stats) = plan(&record, &MeshTolerance::chord(0.005), 114.0_f64.sqrt())?;
    if !stats.unmeshed.is_empty() {
        return Err(format!("Unmeshed faces: {:?}", stats.unmeshed).into());
    }
    let (mesh, refused) = planned.welded()?;
    if !refused.is_empty() {
        return Err(format!("Refused faces: {refused:?}").into());
    }
    measure_mesh("mesh", &mesh);
    Ok(())
}

pub(super) fn measure_mesh(name: &str, mesh: &WeldedMesh) {
    let mut edge_uses = BTreeMap::<(u32, u32), (usize, i32)>::new();
    let mut area = 0.0;
    let mut volume = 0.0;
    for &[i, j, k] in &mesh.triangles {
        let [a, b, c] = [i, j, k].map(|index| {
            let p = mesh.positions[index as usize];
            [p.x, p.y, p.z]
        });
        let normal = cross(sub(b, a), sub(c, a));
        area += dot(normal, normal).sqrt() / 2.0;
        volume += dot(a, cross(b, c)) / 6.0;
        for (from, to) in [(i, j), (j, k), (k, i)] {
            let edge = edge_uses.entry((from.min(to), from.max(to))).or_default();
            edge.0 += 1;
            edge.1 += if from < to { 1 } else { -1 };
        }
    }
    let open = edge_uses.values().filter(|(count, _)| *count == 1).count();
    let bad = edge_uses.values().filter(|(count, order)| *count > 2 || (*count == 2 && *order != 0)).count();
    let euler = mesh.positions.len() as isize - edge_uses.len() as isize + mesh.triangles.len() as isize;
    println!("{name}\t{}\t{}\t{open}\t{bad}\t{euler}\t{area:.17}\t{volume:.17}",
        mesh.positions.len(), mesh.triangles.len());
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}
