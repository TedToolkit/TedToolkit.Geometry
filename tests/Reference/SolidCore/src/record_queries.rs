//! Captures typed pcurve intervals and record-level material contacts.

use solidcore::{
    Kernel, Vec3, boolean::api_brep::boolean_difference,
    primitive::api_primitives::create_box,
};
use solidcore_convert::brep::to_record;
use solidcore_record::brep::{Brep, Curve, Curve2, Loop, OrientedFace, Shell, part::{Contact, compound}};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    for (name, curve) in [
        ("uv-linear", Curve2::Spline { knots: vec![2., 2., 5., 5.], points: vec![[0., 0.], [2., 1.]] }),
        ("uv-unclamped", Curve2::Spline { knots: vec![-2., -1., 0., 1., 2., 3., 4.],
            points: vec![[0., 0.], [1., 1.], [2., 0.], [3., 1.]] }),
        ("uv-rational", Curve2::RationalSpline { knots: vec![4., 4., 4., 9., 9., 9.],
            homogeneous: vec![[1., 0., 1.], [0.5, 0.5, 0.5], [0., 1., 1.]] }),
        ("uv-empty", Curve2::Spline { knots: vec![], points: vec![] }),
        ("uv-constant", Curve2::Spline { knots: vec![-5., 7.], points: vec![[1., 2.]] }),
    ] {
        if let Some([a, b]) = curve.interval() {
            println!("{name}\t1\t{a}\t{b}");
        } else {
            println!("{name}\t0");
        }
    }

    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let offset = Vec3::new(2., 2., 0.);
    let mut first = create_box(&mut k, Vec3::ZERO, 2., 2., 2.)?;
    let mut second = create_box(&mut k, offset, 2., 2., 2.)?;
    let first = to_record(&mut k, &mut first)?.0;
    let second = to_record(&mut k, &mut second)?.0;
    let copies = compound(&[&first, &second])?.brep;
    capture("copied-edge", &copies)?;
    let common: Vec<_> = copies.edges.iter().enumerate().filter(|(_, edge)| edge.vertices.iter().all(|&vertex| {
        let [x, y, _] = copies.vertices[vertex as usize].point;
        x == 2. && y == 2.
    })).map(|(index, _)| index).collect();
    let &[shared, duplicate] = common.as_slice() else { panic!("expected exactly two copies of the common edge") };

    let mut alternate = copies.clone();
    alternate.edges[duplicate].curve = Curve::Spline {
        knots: vec![0., 0., 0., 1., 1., 1.], points: vec![[2., 2., 0.], [2., 2., 1.], [2., 2., 2.]],
    };
    capture("different-support", &alternate)?;

    let mut connected = copies;
    let (kept, removed) = (connected.edges[shared].vertices, connected.edges[duplicate].vertices);
    assert_eq!(kept.map(|i| connected.vertices[i as usize].point), removed.map(|i| connected.vertices[i as usize].point));
    for edge in &mut connected.edges {
        edge.vertices = edge.vertices.map(|v| removed.iter().position(|&old| old == v).map_or(v, |i| kept[i]));
    }
    for face in &mut connected.faces {
        for boundary in &mut face.loops {
            if let Loop::Edges { edges } = boundary {
                for edge in edges.iter_mut().filter(|edge| edge.edge as usize == duplicate) {
                    edge.edge = shared as u32;
                }
            }
        }
    }
    capture("edge", &connected.canonical()?.brep)?;

    let mut adjacent = create_box(&mut k, Vec3::new(2., 0., 0.), 2., 2., 2.)?;
    let adjacent = to_record(&mut k, &mut adjacent)?.0;
    let mut partition = compound(&[&first, &adjacent])?.brep;
    // Author shared ownership of the common planar interface in the portable record.
    // The pinned kernel exporter does not export faces between two material regions.
    let [left, right] = [1, 2].map(|region| partition.regions[region].shells[0] as usize);
    let (left_face, right_position) = (interface(&partition, left).1, interface(&partition, right).0);
    let Shell::Faces { faces, .. } = &mut partition.shells[right] else { unreachable!() };
    faces[right_position] = OrientedFace { face: left_face.face, forward: !left_face.forward };
    capture("face", &partition)?;

    for (name, offset) in [
        ("point", Vec3::new(2., 2., 2.)),
        ("near", Vec3::new(2. + 1e-10, 2., 2.)), ("disjoint", Vec3::new(4., 3., 4.)),
    ] {
        let mut second = create_box(&mut k, offset, 2., 2., 2.)?;
        let second = to_record(&mut k, &mut second)?.0;
        capture(name, &compound(&[&first, &second])?.brep)?;
    }

    let outer = create_box(&mut k, Vec3::new(-1., -1., -1.), 4., 4., 4.)?;
    let inner = create_box(&mut k, Vec3::new(-0.5, -0.5, -0.5), 3., 3., 3.)?;
    let mut wall = boolean_difference(&mut k, outer, inner)?;
    let wall = to_record(&mut k, &mut wall)?.0;
    let mut separated = compound(&[&wall, &first])?.brep;
    let void_index = separated.regions.iter().position(|r| r.void).expect("one void");
    separated.regions.swap(2, void_index);
    capture("void", &separated.canonical()?.brep)?;
    Ok(())
}

fn interface(body: &Brep, shell_index: usize) -> (usize, OrientedFace) {
    let Shell::Faces { faces, .. } = &body.shells[shell_index] else { unreachable!() };
    faces.iter().copied().enumerate().find(|(_, side)| {
        let Loop::Edges { edges } = &body.faces[side.face as usize].loops[0] else { unreachable!() };
        edges.iter().all(|edge| body.edges[edge.edge as usize].vertices.iter()
            .all(|&vertex| body.vertices[vertex as usize].point[0] == 2.))
    }).expect("coincident interface")
}

fn capture(name: &str, body: &Brep) -> Result<(), Box<dyn std::error::Error>> {
    let material = body.material_regions();
    let contacts = body.region_contacts()?;
    print!("{name}\t{}", material.len());
    for index in &material {
        print!("\t{index}");
    }
    for contact in contacts {
        let [a, b] = contact.regions.map(|i| material[i]);
        let kind = match contact.contact { Contact::Vertex => 0, Contact::Edge => 1, Contact::Face => 2 };
        print!("\t{a}\t{b}\t{kind}");
    }
    println!();
    println!("{name}-body\t{}", serde_json::to_string(body)?);
    Ok(())
}
