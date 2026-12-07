use solidcore::{
    Kernel, Vec3,
    curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}, from_parameters::from_parameters, line::Line,
        proximity::Overlap},
    geom::{extent1d::Extent1d, global_solver::SolverOperation, tol::USE_DEFAULT},
    math::Point3,
    surface::from_parameters::from_parameters as support,
    topology::brep::{p3::new_brep, sheet::face_on},
};
use solidcore_ops::{Body, Order, continuity::{sheet_seams, ContinuityTolerances, G1AllAlong}};
use solidcore_record::brep::{Curve as CurveRecord, Surface};

pub(super) fn run() {
    overlaps();
    seams(&mut Kernel::default());
}

fn overlaps() {
    let k = Kernel::default();
    let line = |a, b, y| segment([a, y, 0.], [b, y, 0.]);
    let reference = line(0., 10., 0.);
    for (name, curve, radius) in [
        ("overlap-partial", line(5., 15., 0.), 0.01),
        ("overlap-reversed", line(15., 5., 0.), 0.01),
        ("overlap-offset", line(5., 15., 0.001), 0.01),
        ("overlap-apart", line(0., 10., 0.5), 0.01),
        ("overlap-point", line(10., 20., 0.), 0.01),
    ] {
        emit_overlap(name, reference.proved_overlap(&k, &reference.natural_interval(), &curve, &curve.natural_interval(), radius).unwrap());
    }

    let whole = Extent1d::from_min_max(0., 1.);
    let axis = line(0., 1., 0.);
    for (name, points) in [
        ("overlap-broken", [0., 0.1, 0.9, 1.]),
        ("overlap-joined", [0., 0.5, 0.5, 1.]),
    ] {
        let record = CurveRecord::Spline { knots: vec![0., 0., 0.5, 0.5, 1., 1.],
            points: points.into_iter().map(|x| [x, 0., 0.]).collect() };
        let converted = solidcore_convert::curve(&record).unwrap();
        let spline = from_parameters(&k, &converted, [0., 1.]).unwrap().curve;
        emit_overlap(name, axis.proved_overlap(&k, &whole, &spline, &whole, 0.01).unwrap());
        if name == "overlap-broken" {
            let first = Extent1d::from_min_max(0., 0.05);
            let second = Extent1d::from_min_max(0., 0.25);
            emit_overlap("overlap-before-break", axis.proved_overlap(&k, &first, &spline, &second, 0.01).unwrap());
        }
    }

    let circle = |x, y| Curve::from(Ellipse::new(&k, Point3::ZERO, x, y,
        Extent1d::from_min_max(0., 360.), 4., 4., &EllipseOptions::default()).unwrap());
    let a = circle(Vec3::X, Vec3::Y);
    for (name, b) in [
        ("overlap-closed", circle(Vec3::X, Vec3::Y)),
        ("overlap-shifted-seam", circle(Vec3::Y, -Vec3::X)),
        ("overlap-reversed-loop", circle(Vec3::X, -Vec3::Y)),
    ] {
        emit_overlap(name, a.proved_overlap(&k, &a.natural_interval(), &b, &b.natural_interval(), 0.001).unwrap());
    }
    let half = (0.1_f64 / 4.).asin();
    let y = 4. * half.cos();
    let p = [-0.1, y, 0.];
    let q = [0.1, y, 0.];
    let chord = segment(p, q);
    let foot = |point| a.drop_point(&k, &a.natural_interval(), Point3::from_array(point), None,
        1e-10, None, SolverOperation::Minimize).unwrap().parameter;
    let arc = Extent1d::from_min_max(foot(q), foot(p));
    for (name, factor) in [("overlap-below-sagitta", 0.5), ("overlap-above-sagitta", 1.01)] {
        emit_overlap(name, chord.proved_overlap(&k, &chord.natural_interval(), &a, &arc, factor * (4. - y)).unwrap());
    }
    let chord_range = chord.natural_interval();
    let distance = 4. - y;
    let cover = |radius| [(Vec3::from(p), radius), (Vec3::from(q), radius)];
    super::row("overlap-directed", [
        chord.proved_near(&k, &chord_range, &a, &arc, distance * 1.001, &[]).unwrap(),
        a.proved_near(&k, &arc, &chord, &chord_range, distance * 1.001, &[]).unwrap(),
        chord.proved_near(&k, &chord_range, &a, &arc, distance * 0.999, &[]).unwrap(),
        a.proved_near(&k, &arc, &chord, &chord_range, distance * 0.999, &[]).unwrap(),
        chord.proved_near(&k, &chord_range, &a, &arc, distance * 0.5, &cover(0.11)).unwrap(),
        chord.proved_near(&k, &chord_range, &a, &arc, distance * 0.5, &cover(0.04)).unwrap(),
    ].map(flag));
    let short = line(2., 8., 0.);
    super::row("overlap-asymmetric", [
        short.proved_near(&k, &short.natural_interval(), &reference, &reference.natural_interval(), 0.01, &[]).unwrap(),
        reference.proved_near(&k, &reference.natural_interval(), &short, &short.natural_interval(), 0.01, &[]).unwrap(),
        short.proved_together(&k, &short.natural_interval(), &reference, &reference.natural_interval(), 0.01, &[]).unwrap(),
    ].map(flag));
}

fn seams(k: &mut Kernel) {
    let flat = |height| Surface::Plane { origin: [0., 0., height], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] };
    let (first, a) = sheet(k, flat(0.), [[-4., 0.], [0., 8.]]);
    let (second, b) = sheet(k, flat(0.), [[0., 4.], [2., 6.]]);
    let (third, c) = sheet(k, flat(0.), [[0., 4.], [6., 8.]]);
    let (raised, d) = sheet(k, flat(0.0005), [[0., 4.], [2., 6.]]);
    let arch = Surface::Spline { u_knots: vec![0., 0., 1., 1.], v_knots: vec![0., 0., 0., 1., 1., 1.],
        points: [0., 4.].into_iter().map(|x| vec![[x, 2., 0.], [x, 4., 1.], [x, 6., 0.]]).collect() };
    let (arched, e) = sheet(k, arch, [[0., 1.], [0., 1.]]);
    let limits = ContinuityTolerances { gap_mm: 1e-8, angle_rad: 1e-5, curvature_per_mm: 1e-7,
        curvature_change_per_mm2: 1e-7, curvature_change_rate_per_mm3: 1e-7 };
    for (name, bodies) in [
        ("sheets-partial", vec![(&first, &a), (&second, &b)]),
        ("sheets-raised", vec![(&first, &a), (&raised, &d)]),
        ("sheets-ordered", vec![(&first, &a), (&second, &b), (&third, &c)]),
        ("sheets-unproved", vec![(&first, &a), (&arched, &e)]),
    ] {
        let out = sheet_seams(&bodies, 0.001, 5, limits).unwrap();
        let mut row = vec![out.seams.len() as f64, out.unproved.len() as f64, out.unmeasured.len() as f64];
        for seam in out.seams {
            row.extend(seam.sheets.map(|i| i as f64));
            row.extend(seam.along.into_iter().flatten());
            row.push(seam.report.order_at_stations.map_or(-1., |grade| grade as f64));
            row.push(flag(matches!(seam.report.g1_all_along, G1AllAlong::NotDecided(_))));
            row.push(seam.report.stations.len() as f64);
            for station in seam.report.stations {
                row.extend([station.edge_fraction, station.point[0], station.point[1], station.point[2],
                    station.gap_mm, station.normal_angle_rad, station.curvature_jump_per_mm,
                    station.curvature_change_jump_per_mm2, station.curvature_change_rate_jump_per_mm3]);
            }
        }
        for pair in out.unproved {
            row.extend(pair.sheets.map(|i| i as f64));
        }
        super::row(name, row);
    }
    super::row("sheets-invalid", [
        sheet_seams(&[(&first, &a)], 0.001, 5, limits).is_err(),
        sheet_seams(&[(&first, &a), (&first, &a)], 0.001, 5, limits).is_err(),
        sheet_seams(&[(&first, &a), (&second, &b)], 0., 5, limits).is_err(),
        sheet_seams(&[(&first, &a), (&second, &b)], 0.001, 2, limits).is_err(),
        sheet_seams(&[(&first, &a), (&second, &b)], 0.001, 5, ContinuityTolerances { gap_mm: f64::NAN, ..limits }).is_err(),
    ].map(flag));
}

fn segment(a: [f64; 3], b: [f64; 3]) -> Curve {
    Curve::from(Line::from_points(Point3::from_array(a), Point3::from_array(b), 3))
}

fn sheet(k: &mut Kernel, surface: Surface, domain: [[f64; 2]; 2]) -> (Body, Order) {
    let mut result = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let geometry = solidcore_convert::surface(&surface).unwrap();
    let (geometry, domain) = support(k, &geometry, domain).unwrap();
    face_on(k, &mut result, geometry, &domain).unwrap();
    result.refresh_cached_topology();
    let body = Body::from_kernel(result);
    let (_, order) = body.to_record().unwrap();
    (body, order)
}

fn emit_overlap(name: &str, overlap: Overlap) {
    let (status, run) = match overlap {
        Overlap::Apart => { super::row(name, [0.]); return; }
        Overlap::Proved(run) => (1., run),
        Overlap::Unproved(run) => (2., run),
    };
    super::row(name, [status, flag(run.same_sense)].into_iter().chain(run.fractions.into_iter().flatten()));
}

fn flag(status: bool) -> f64 { f64::from(u8::from(status)) }
