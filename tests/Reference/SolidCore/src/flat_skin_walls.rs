use solidcore::{Kernel, Vec3};
use solidcore::nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic};
use solidcore::surface::surface::Surface;
use solidcore::sweep::skin_flat_walls::flat_walls_as_planes;
use solidcore::topology::brep::sheet::sheet_on;
use solidcore_ops::{Body, sweep::{Curve, LoftEnd, controlled::{ControlledSweep, Piece, sweep_controlled}, loft_with_ends}};
use solidcore_record::brep::Surface as RecordSurface;
use std::error::Error;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let axis = Vec3::new(1., 2., 3.).unitize()?;
    let (sin, cos) = 37_f64.to_radians().sin_cos();
    let translate = Vec3::new(10000., -20000., 30000.);
    let rotate = |p: Vec3| translate + p * cos + axis.cross(p) * sin + axis * (axis.dot(p) * (1. - cos));
    for (key, bow) in [("flat-wall-tilted-rational", 0.), ("flat-wall-bowed-rational", 0.001)] {
        let grid = [(0., 0., 1.), (700., bow, 0.73), (1600., 0., 1.)].into_iter().map(|(x,z,w)|
            [(0., w), (900. + x / 8., w * 1.2)].into_iter().map(|(y,w)| {
                let p = rotate(Vec3::new(x,y,z)) * w;
                CPoint::new(p.x, p.y, p.z, w)
            }).collect()).collect();
        let s = srf_basic::Surface::new(grid, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?;
        let (mut sheet, _) = sheet_on(&mut k, Surface::from(BSplineSurface::from_nurb(s, false)), 1e-6)?;
        let faces = sheet.face_list().to_vec();
        let changed = flat_walls_as_planes(&k, &mut sheet, &faces)?.len();
        let body = Body::from_kernel(sheet);
        let (record, _) = body.to_record()?;
        emit(key, &[changed as f64, plane_count(&record.faces) as f64, body.area(1e-8)?,
            record.edges.len() as f64, record.vertices.len() as f64]);
    }

    let square = |x: f64, s: f64, z: f64| {
        let p = [[x-s, -s, z], [x+s, -s, z], [x+s, s, z], [x-s, s, z]];
        (0..4).map(|i| Curve::Line { start: p[i], end: p[(i+1)%4] }).collect::<Vec<_>>()
    };
    let end = LoftEnd::Square { weight: 1. };
    for (key, top) in [("flat-wall-loft-stacked", square(0., 5., 8.)), ("flat-wall-loft-shifted", square(6., 5., 8.))] {
        let body = loft_with_ends(&[square(0., 5., 0.), top], true, [end; 2])?;
        let (record, _) = body.to_record()?;
        emit(key, &[plane_count(&record.faces) as f64, record.faces.len() as f64, body.volume(1e-9)?]);
    }
    let paths = [
        ("flat-wall-sweep-straight", Piece::Line { a:[0.;3], b:[0.,0.,10.] }),
        ("flat-wall-sweep-arc", Piece::Arc { centre:[-20.,0.,0.], axis:[0.,-1.,0.], start:[0.;3], angle:0.8 }),
    ];
    for (key, path) in paths {
        let (body, provenance) = sweep_controlled(&square(0., 1., 0.), [0.,0.,1.], &[path], &ControlledSweep::default())?;
        let (record, _) = body.to_record()?;
        let mut planes = 0;
        for (face, _) in &provenance.walls {
            planes += usize::from(matches!(record.faces[*face].surface, RecordSurface::Plane { .. } | RecordSurface::PlaneThrough { .. }));
        }
        emit(key, &[planes as f64, provenance.walls.len() as f64, body.area(1e-8)?]);
    }
    Ok(())
}

fn plane_count(faces: &[solidcore_record::brep::Face]) -> usize {
    faces.iter().filter(|face| matches!(face.surface, RecordSurface::Plane { .. } | RecordSurface::PlaneThrough { .. })).count()
}

fn emit(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
