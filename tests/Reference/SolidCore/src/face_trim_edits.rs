use solidcore_ops::{Body, Error, make_box, sweep::{Curve, planar_faces, project_curves}, trim::{remove_faces, split_face_by_curves}};

#[path = "joined_sheet_fixture.rs"]
mod joined_sheet_fixture;

const TOL: f64 = 1e-6;

fn line(start: [f64; 3], end: [f64; 3]) -> Curve {
    Curve::Line { start, end }
}

fn square(a: f64, b: f64, z: f64) -> Vec<Curve> {
    let corners = [[a, a, z], [b, a, z], [b, b, z], [a, b, z]];
    (0..4).map(|i| line(corners[i], corners[(i + 1) % 4])).collect()
}

fn measures(body: &Body) -> Vec<f64> {
    let mut result = body.counts().unwrap().map(|n| n as f64).to_vec();
    result.push(body.area(1e-8).unwrap());
    result
}

pub(super) fn run() {
    let body = planar_faces(&square(0., 20., 0.)).unwrap();
    let (_, order) = body.to_record().unwrap();
    let across = line([-5., 10., 5.], [25., 10., 5.]);
    let slit = line([5., 10., 5.], [15., 10., 5.]);
    let project = |curves: &[Curve]| project_curves(&body, &order, 0, curves, [0., 0., -1.], TOL).unwrap()
        .into_iter().map(|(curve, _)| curve).collect::<Vec<_>>();
    let circle = Curve::Arc { center: [10., 10., 0.], axis: [0., 0., 1.], reference: [1., 0., 0.], radius: 4.,
        start: 0., end: std::f64::consts::TAU };
    for (key, curves) in [
        ("square", project(&square(5., 15., 5.))), ("across", project(std::slice::from_ref(&across))),
        ("cross", project(&[across.clone(), line([10., -5., 5.], [10., 25., 5.])])), ("circle", vec![circle]),
        ("slit", project(std::slice::from_ref(&slit))), ("away", vec![line([30., 30., 0.], [40., 30., 0.])]),
        ("dangling", project(&[across, line([10., 10., 5.], [10., 15., 5.])])),
    ] {
        let result = split_face_by_curves(&body, &order, 0, &curves, TOL);
        if matches!(key, "slit" | "away" | "dangling") {
            assert_eq!(result.err(), Some(Error::CurveDoesNotCut), "{key}");
            super::row(&format!("trim-face-{key}"), [0.]);
            continue;
        }

        let (cut, regions) = result.unwrap_or_else(|e| panic!("{key}: {e:?}"));
        let (_, cut_order) = cut.to_record().unwrap();
        let mut patches: Vec<_> = regions.iter().map(|r| (r.face, cut.face_area(&cut_order, r.face, 1e-8).unwrap(), r.inside)).collect();
        let code = |p: [f64; 3]| {
            assert!(p[2].abs() < TOL && p[0] > 0. && p[0] < 20. && p[1] > 0. && p[1] < 20.);
            match key {
                "square" => u8::from(p[0] > 5. && p[0] < 15. && p[1] > 5. && p[1] < 15.),
                "circle" => u8::from((p[0] - 10.).hypot(p[1] - 10.) < 4.),
                "across" => u8::from(p[1] > 10.),
                _ => u8::from(p[0] > 10.) + 2 * u8::from(p[1] > 10.),
            }
        };
        patches.sort_by_key(|&(face, _, p)| (code(p), face));
        let mut data = vec![regions.len() as f64];
        data.extend(measures(&cut));
        for &(_, area, p) in &patches {
            data.extend([f64::from(code(p)), area]);
        }
        super::row(&format!("trim-face-{key}"), data);
        if key == "square" {
            let inner = remove_faces(&cut, &cut_order, &[patches[0].0]).unwrap();
            let outer = remove_faces(&cut, &cut_order, &[patches[1].0]).unwrap();
            super::row("trim-remove-inner", measures(&inner));
            super::row("trim-remove-outer", measures(&outer));
            assert_eq!(cut.counts().unwrap()[0], 2);
        }
    }
    let cube = make_box([0.; 3], [2.; 3]).unwrap();
    let (_, cube_order) = cube.to_record().unwrap();
    let opened = remove_faces(&cube, &cube_order, &[0]).unwrap();
    assert_eq!(opened.volume(1e-8).unwrap_or(0.), 0.);
    super::row("trim-remove-box", measures(&opened));

    let cases: &[(&[usize], Error)] = &[(&[], Error::Argument), (&[0, 0], Error::Argument), (&[1], Error::Argument), (&[0], Error::Empty)];
    super::row("trim-remove-invalid", cases.iter().map(|(faces, expected)|
        f64::from(u8::from(remove_faces(&body, &order, faces).err().as_ref() == Some(expected)))));

    open_curves(&body);
    remove_book_page();
    periodic_face();
}

fn periodic_face() {
    use solidcore_record::brep::Surface;

    let body = solidcore_ops::make_cylinder([0.; 3], 3., 5.).unwrap();
    let (record, order) = body.to_record().unwrap();
    let wall = record.faces.iter().position(|face| matches!(face.surface, Surface::Cylinder { .. })).unwrap();
    let ring = |height, reference, axis| Curve::Arc { center: [0., 0., height], axis, reference, radius: 3.,
        start: 0., end: std::f64::consts::TAU };
    let z = [0., 0., 1.];
    let x = [1., 0., 0.];
    let pi = std::f64::consts::PI;
    let arc = |start, end| Curve::Arc { center: [0., 0., 2.], axis: z, reference: x, radius: 3., start, end };
    for (key, cutters) in [
        ("ring", vec![ring(2., x, z)]),
        ("ring-shifted", vec![ring(2., [0., 1., 0.], z)]),
        ("ring-reversed", vec![ring(2., x, [0., 0., -1.])]),
        ("rings", vec![ring(3., x, z), ring(1., x, z)]),
        ("seam", vec![line([3., 0., 0.], [3., 0., 5.])]),
        ("generator", vec![line([0., 3., 0.], [0., 3., 5.])]),
        ("arc-ring", vec![arc(1.5*pi, 3.*pi), arc(pi, 1.5*pi)]),
        ("arc-slit", vec![arc(1.5*pi, 3.*pi)]),
    ] {
        capture(key, split_face_by_curves(&body, &order, wall, &cutters, TOL));
    }

    let frustum = solidcore_ops::make_cone([0.;3], 3., 1., 4.).unwrap();
    let (record, order) = frustum.to_record().unwrap();
    let wall = record.faces.iter().position(|face| matches!(face.surface, Surface::Cone { .. })).unwrap();
    let section = Curve::Arc { center: [0.,0.,2.], axis: z, reference: x, radius: 2., start: 0., end: 2.*pi };
    capture("frustum", split_face_by_curves(&frustum, &order, wall, &[section], TOL));

    fn capture(key: &str, result: Result<(Body, Vec<solidcore_ops::trim::Region>), Error>) {
        match result {
            Ok((cut, regions)) => {
                let (record, order) = cut.to_record().unwrap();
                let mut patches: Vec<_> = regions.iter().map(|r| (r.inside[2], cut.face_area(&order, r.face, 1e-8).unwrap())).collect();
                patches.sort_by(|a, b| a.0.total_cmp(&b.0));
                let mut heights: Vec<_> = record.vertices.iter().map(|v| v.point[2]).collect();
                heights.sort_by(f64::total_cmp);
                let mut output = vec![regions.len() as f64];
                output.extend(measures(&cut));
                output.push(cut.volume(1e-8).unwrap());
                output.extend(patches.into_iter().map(|v| v.1));
                output.extend(heights);
                super::row(&format!("trim-periodic-{key}"), output);
            }
            Err(error) => {
                assert!(matches!(key, "seam" | "arc-slit") && error == Error::CurveDoesNotCut, "{key}: {error:?}");
                super::row(&format!("trim-periodic-{key}"), [0.]);
            }
        }
    }
}

fn open_curves(square: &Body) {
    use solidcore_record::brep::Curve as RecordCurve;

    let cubic = Curve::Nurbs { degree: 3,
        points: vec![[-4., 2., 0., 1.], [4., 3., 0., 1.], [16., 11., 0., 1.], [24., 14., 0., 1.]],
        knots: vec![0., 0., 0., 0., 1., 1., 1., 1.] };
    let branch = line([10., 7.25, 0.], [10., 20., 0.]);
    geometry("cubic", square, std::slice::from_ref(&cubic));
    geometry("cubic-branch-first", square, &[branch, cubic]);

    let bezier = |points: &[[f64; 3]], weight: f64| {
        let degree = points.len() - 1;
        Curve::Nurbs { degree,
            points: points.iter().enumerate().map(|(i, &[x,y,z])| [x, y, z, if i == 0 || i == degree { 1. } else { weight }]).collect(),
            knots: [vec![0.; degree + 1], vec![1.; degree + 1]].concat() }
    };
    let first = bezier(&[[-4., 3., 0.], [2., 4., 0.], [6., 6., 0.], [10., 9., 0.]], 1.);
    let second = bezier(&[[24., 12., 0.], [20., 14., 0.], [14., 13., 0.], [10., 9., 0.]], 1.);
    geometry("chain", square, &[first.clone(), second.clone()]);
    let (_, order) = square.to_record().unwrap();
    let dangling = [first.clone(), second.clone(), line([10., 9., 0.], [10., 13., 0.])];
    let refusal = split_face_by_curves(square, &order, 0, &dangling, TOL);
    assert_eq!(refusal.err(), Some(Error::CurveDoesNotCut));
    super::row("trim-open-chain-dangling", measures(square));
    geometry("chain-with-branch", square, &[line([10., 9., 0.], [10., 20., 0.]), second, first]);
    let upper = bezier(&[[5., 10., 0.], [10., 16., 0.], [15., 10., 0.]], 0.8);
    let lower = bezier(&[[5., 10., 0.], [10., 4., 0.], [15., 10., 0.]], 0.8);
    geometry("loop-pair", square, &[upper, lower]);
    let a = bezier(&[[0., 8., 0.], [6., 4., 0.], [34./3., 32./3., 0.], [12., 12., 0.]], 1.);
    let b = bezier(&[[20., 12., 0.], [14., 16., 0.], [26./3., 28./3., 0.], [8., 8., 0.]], 1.);
    geometry("interior-crossings", square, &[a.clone(), b.clone()]);
    geometry("interior-crossings-reversed", square, &[b, a]);

    let points = [[-4., 2., 0.], [4., 3., 0.], [16., 11., 0.], [24., 14., 0.]];
    let (from_start, _) = split_cubic(points, 0.75);
    let (_, to_end) = split_cubic(points, 0.25);
    geometry("overlap", square, &[bezier(&from_start, 1.), bezier(&to_end, 1.)]);
    let interior = bezier(&[[3., 3., 0.], [7., 4., 0.], [10., 8., 0.]], 0.8);
    let duplicate = split_face_by_curves(square, &order, 0, &[interior.clone(), interior], TOL);
    assert_eq!(duplicate.err(), Some(Error::CurveDoesNotCut));
    super::row("trim-open-overlap-slit", measures(square));

    let crossed = bezier(&[[0., 5., 0.], [40., 17., 0.], [-20., 17., 0.], [20., 5., 0.]], 1.);
    geometry("self-cross", square, &[crossed]);

    let disk = planar_faces(&[Curve::Arc { center: [0.; 3], axis: [0., 0., 1.], reference: [1., 0., 0.], radius: 5.,
        start: 0., end: std::f64::consts::TAU }]).unwrap();
    geometry("disk", &disk, &[line([-8., 1., 0.], [8., 1., 0.])]);

    let record_line = |start: [f64; 3], end: [f64; 3]| RecordCurve::Spline { knots: vec![0., 0., 1., 1.], points: vec![start, end] };
    let saddle = solidcore_ops::surface::ruled(&record_line([-1., -1., 1.], [1., -1., -1.]),
        &record_line([-1., 1., -1.], [1., 1., 1.]), false).unwrap();
    let (body, _) = Body::from_record(&saddle, true).unwrap();
    let cutter = [line([0., -1., 0.], [0., 1., 0.])];
    let (cut, regions) = geometry("saddle", &body, &cutter);
    let (_, order) = cut.to_record().unwrap();
    let negative = regions.iter().find(|r| r.inside[0] < 0.).unwrap();
    let retained = remove_faces(&cut, &order, &[negative.face]).unwrap();
    let (record, _) = retained.to_record().unwrap();
    let curvature = solidcore_ops::continuity::principal_curvatures(&record, &[[-1., 0., 0.]]).unwrap();
    let p = curvature[0].unwrap();
    super::row("trim-open-saddle-keep", [p.k1, p.k2, p.gaussian, p.mean]);

    fn split_cubic([a, b, c, d]: [[f64; 3]; 4], t: f64) -> ([[f64; 3]; 4], [[f64; 3]; 4]) {
        let lerp = |x: [f64; 3], y: [f64; 3]| std::array::from_fn(|i| x[i] + t * (y[i] - x[i]));
        let (ab, bc, cd) = (lerp(a, b), lerp(b, c), lerp(c, d));
        let (abc, bcd) = (lerp(ab, bc), lerp(bc, cd));
        let joint = lerp(abc, bcd);
        ([a, ab, abc, joint], [joint, bcd, cd, d])
    }

    fn geometry(key: &str, body: &Body, curves: &[Curve]) -> (Body, Vec<solidcore_ops::trim::Region>) {
        let (_, order) = body.to_record().unwrap();
        let (cut, regions) = split_face_by_curves(body, &order, 0, curves, TOL).unwrap_or_else(|e| panic!("{key}: {e:?}"));
        let (_, order) = cut.to_record().unwrap();
        let mut areas: Vec<_> = regions.iter().map(|r| cut.face_area(&order, r.face, 1e-8).unwrap()).collect();
        areas.sort_by(f64::total_cmp);
        super::row(&format!("trim-open-{key}"), [regions.len() as f64].into_iter().chain(measures(&cut)).chain(areas));
        (cut, regions)
    }
}

fn remove_book_page() {
    use solidcore::{Kernel, topology::{brep::p5, edgeuse::p1 as eu}};

    let rays = [[1., 0.], [0., 1.], [-1., 0.], [0., 1.], [0., -1.]];
    let order = [0, 3, 1, 2, 4];
    let record = joined_sheet_fixture::joined_sheets(&rays, &order);
    record.validate().unwrap();
    let mut k = Kernel::default();
    let (mut b, ids) = solidcore_convert::brep::to_kernel(&mut k, &record, true).unwrap();
    let walk = |brep: &solidcore::Brep| {
        let edge = ids.edges[0];
        let first = eu::primary_edgeuse(brep, edge).unwrap().unwrap();
        let mut use_ = first;
        let mut cycle = Vec::new();
        loop {
            let face = eu::face(brep, use_).unwrap().unwrap();
            cycle.push(ids.faces.iter().position(|id| *id == face).unwrap());
            use_ = eu::radial(brep, eu::mate(brep, use_).unwrap().unwrap()).unwrap().unwrap();
            if use_ == first { break; }
            assert!(cycle.len() <= rays.len());
        }
        cycle
    };
    let before = walk(&b);
    // The paired kernel traversal can be opposite the record's increasing radial direction.
    let reversed = before[(before.iter().position(|&f| f == 0).unwrap() + 1) % order.len()] != order[1] as usize;
    let canon = |mut cycle: Vec<usize>| {
        if reversed { cycle.reverse(); }
        let anchor = cycle.iter().position(|f| Some(f) == cycle.iter().min()).unwrap();
        cycle.rotate_left(anchor);
        cycle
    };
    assert_eq!(canon(before), order.map(|f| f as usize));
    b.set_editing_enabled(true);
    p5::remove_faces(&mut k, &mut b, true, &[ids.faces[0]]).unwrap();
    let cycle = canon(walk(&b));
    assert_eq!(cycle, [1, 2, 4, 3]);
    super::row("trim-remove-radial", [b.face_list().len(), b.edge_list().len(), b.vertex_list().len()]
        .into_iter().chain(cycle).map(|n| n as f64));
}
